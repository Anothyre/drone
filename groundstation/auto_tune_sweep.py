#!/usr/bin/env python3
"""
Standalone offline PID auto-sweep for TOP/GND Flight Controller V3.
Pure Python stdlib - no browser, no bridge.py, no internet needed.

Connects directly to 192.168.4.1:14550 (uplink + TUNE) and 0.0.0.0:14551 (TELM).
Runs 6 PID configurations (Ki=0 for non-final battery mount) with optional mini step pulses,
logs full 50 Hz telemetry to logs/sweep_YYYYMMDD_HHMMSS.csv, and prints a ranked summary.

Emergency KILL at any time: SPACE, q, or Ctrl+C.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import math
import os
from pathlib import Path
import select
import socket
import struct
import sys
import termios
import time
import tty

CTRL_MAGIC = 0x44524F4E  # "DRON" (29 B)
TUNE_MAGIC = 0x54554E45  # "TUNE" (48 B)
TELM_MAGIC = 0x54454C4D  # "TELM" (80 B)

CTRL_STRUCT = struct.Struct("<IHIffffB")      # 27 B + 2 B CRC16 = 29 B
TUNE_STRUCT = struct.Struct("<IH10f")         # 46 B + 2 B CRC16 = 48 B
TELM_STRUCT = struct.Struct("<IHI4f3f3f4f4HBBHH")  # 80 B

EV_NONE = 0
EV_ARM = 4
EV_ABORT = 12

RATE_HZ = 50
PERIOD_S = 1.0 / RATE_HZ
TELEM_PORT = 14551
MAX_TILT_DEG = 40.0
TLM_TIMEOUT_S = 1.0


@dataclass(frozen=True)
class PidCfg:
    name: str
    ang_kp: float
    rp_kp: float
    rp_ki: float
    rp_kd: float
    d_lpf: float
    yaw_kp: float = 0.0030
    yaw_ki: float = 0.0000
    max_ang: float = 25.0
    max_thr: float = 0.72
    idle: float = 0.05


SWEEP_CONFIGS: list[PidCfg] = [
    PidCfg("BASE_SOFT", 4.5, 0.0010, 0.0, 0.000035, 16.0),
    PidCfg("MID_BAL",   4.5, 0.0014, 0.0, 0.000045, 16.0),
    PidCfg("HIGH_PD",   4.5, 0.0018, 0.0, 0.000055, 16.0),
    PidCfg("LOW_D",     4.5, 0.0014, 0.0, 0.000025, 16.0),
    PidCfg("LPF_12",    4.5, 0.0014, 0.0, 0.000045, 12.0),
    PidCfg("SOFT_ANG",  3.5, 0.0014, 0.0, 0.000045, 16.0),
]


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def build_control_packet(seq: int, x: float, y: float, z: float, yaw: float, mode: int) -> bytes:
    ts = int(time.time() * 1000) & 0xFFFFFFFF
    body = CTRL_STRUCT.pack(CTRL_MAGIC, seq & 0xFFFF, ts, x, y, z, yaw, mode & 0xFF)
    return body + struct.pack("<H", crc16_ibm(body + b"\x00\x00"))


def build_tune_packet(seq: int, cfg: PidCfg) -> bytes:
    body = TUNE_STRUCT.pack(
        TUNE_MAGIC,
        seq & 0xFFFF,
        cfg.ang_kp,
        cfg.rp_kp,
        cfg.rp_ki,
        cfg.rp_kd,
        cfg.d_lpf,
        cfg.yaw_kp,
        cfg.yaw_ki,
        cfg.max_ang,
        cfg.max_thr,
        cfg.idle,
    )
    return body + struct.pack("<H", crc16_ibm(body + b"\x00\x00"))


def decode_telemetry(data: bytes) -> dict | None:
    if len(data) != TELM_STRUCT.size:
        return None
    fields = TELM_STRUCT.unpack(data)
    if fields[0] != TELM_MAGIC:
        return None
    if fields[-1] != crc16_ibm(data[:78] + b"\x00\x00"):
        return None
    if not all(math.isfinite(v) for v in fields[3:17]):
        return None
    return {
        "gx": fields[7],
        "gy": fields[8],
        "gz": fields[9],
        "roll": fields[10],
        "pitch": fields[11],
        "yaw": fields[12],
        "alt": fields[13],
        "temp": fields[14],
        "vbat": fields[15],
        "curr": fields[16],
        "m1": fields[17],
        "m2": fields[18],
        "m3": fields[19],
        "m4": fields[20],
        "state": fields[21],
        "flags": fields[22],
        "rx_pps": fields[23],
    }


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v


def key_pressed(fd: int) -> str | None:
    r, _, _ = select.select([fd], [], [], 0.0)
    if not r:
        return None
    try:
        ch = os.read(fd, 16)
    except OSError:
        return None
    if not ch:
        return None
    return ch.decode("latin-1", errors="ignore")


def send_abort_burst(sock: socket.socket, target: tuple[str, int], seq: int) -> int:
    for _ in range(10):
        pkt = build_control_packet(seq, 0.0, 0.0, 0.0, 0.0, EV_ABORT)
        seq = (seq + 1) & 0xFFFF
        try:
            sock.sendto(pkt, target)
        except OSError:
            pass
        time.sleep(0.01)
    return seq


def print_summary(stats_by_cfg: dict[str, list[dict]], csv_path: Path) -> None:
    print("\n\n=== AUTO-SWEEP ERGEBNIS (sortiert nach Roll+Pitch RMS) ===")
    if not stats_by_cfg:
        print("Keine aktiven Messdaten gesammelt.")
        print(f"CSV: {csv_path}")
        return

    rows_out = []
    for name, samples in stats_by_cfg.items():
        if not samples:
            continue
        rolls = [s["roll"] for s in samples]
        pitches = [s["pitch"] for s in samples]
        rm = sum(rolls) / len(rolls)
        pm = sum(pitches) / len(pitches)
        r_rms = math.sqrt(sum((v - rm) ** 2 for v in rolls) / len(rolls))
        p_rms = math.sqrt(sum((v - pm) ** 2 for v in pitches) / len(pitches))
        score = r_rms + p_rms
        r_pk = max(abs(v) for v in rolls)
        p_pk = max(abs(v) for v in pitches)
        spreads = [max(s["m1"], s["m2"], s["m3"], s["m4"]) - min(s["m1"], s["m2"], s["m3"], s["m4"]) for s in samples]
        sp_avg = sum(spreads) / len(spreads)
        sp_max = max(spreads)
        sat_lo = sum(1 for s in samples if min(s["m1"], s["m2"], s["m3"], s["m4"]) <= 1055)
        sat_hi = sum(1 for s in samples if max(s["m1"], s["m2"], s["m3"], s["m4"]) >= 1715)
        rows_out.append((score, name, len(samples), r_rms, p_rms, r_pk, p_pk, sp_avg, sp_max, sat_lo, sat_hi))

    rows_out.sort(key=lambda x: x[0])
    print(f"{'RANK':<4} {'CONFIG':<11} {'N':>4} {'R_RMS':>6} {'P_RMS':>6} {'R_PK':>6} {'P_PK':>6} {'SP_AVG':>7} {'SP_MAX':>7} {'SAT_LO':>6} {'SAT_HI':>6}")
    for i, (_, name, n, rr, pr, rpk, ppk, sa, sm, sl, sh) in enumerate(rows_out, 1):
        print(f"{i:<4} {name:<11} {n:>4} {rr:>5.2f}° {pr:>5.2f}° {rpk:>5.1f}° {ppk:>5.1f}° {sa:>6.0f}µ {sm:>6.0f}µ {sl:>6} {sh:>6}")
    print(f"\nCSV gespeichert: {csv_path}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Standalone offline PID sweep for Drone V3")
    ap.add_argument("--target", default="192.168.4.1:14550", help="Drone IP:port (default 192.168.4.1:14550)")
    ap.add_argument("--throttle", type=float, default=0.30, help="Target sweep throttle 0.15..0.45 (default 0.30)")
    ap.add_argument("--step", type=float, default=0.28, help="Mini stick step 0.0..0.35 (default 0.28; 0=no pulses)")
    ap.add_argument("--dwell", type=float, default=10.0, help="Seconds per PID config (default 10.0)")
    ap.add_argument("--no-prompt", action="store_true", help="Skip Enter confirmation before arming")
    args = ap.parse_args()

    host, _, port_s = args.target.partition(":")
    target = (host.strip(), int(port_s or 14550))
    thr_target = clamp(args.throttle, 0.15, 0.45)
    step_amp = clamp(args.step, 0.0, 0.35)
    dwell_s = max(4.0, args.dwell)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("0.0.0.0", TELEM_PORT))
    except OSError as exc:
        print(f"Port {TELEM_PORT} belegt - zuerst bridge.py stoppen: pkill -f bridge.py ({exc})", file=sys.stderr)
        return 1
    sock.setblocking(False)

    log_dir = Path(__file__).resolve().parent.parent / "logs"
    log_dir.mkdir(exist_ok=True)
    csv_path = log_dir / datetime.now().strftime("sweep_%Y%m%d_%H%M%S.csv")

    print(f"=== Drone V3 Offline PID Auto-Sweep ===")
    print(f"Ziel: {target[0]}:{target[1]} | Throttle: {thr_target:.2f} | Step: {step_amp:.2f} | Dwell: {dwell_s:.1f}s x {len(SWEEP_CONFIGS)} Configs")
    print("NOT-AUS jederzeit: SPACE, q oder Ctrl+C")
    print(f"CSV: {csv_path}")

    if not args.no_prompt:
        input("\nRig frei, Abstand >= 2m, Akku dran? [Enter] startet den Sweep (Ctrl+C bricht ab) ... ")

    seq = 0
    tune_seq = 0
    latest_tlm: dict | None = None
    last_tlm_t = 0.0
    stats_by_cfg: dict[str, list[dict]] = {}

    def drain_telemetry() -> None:
        nonlocal latest_tlm, last_tlm_t
        while True:
            try:
                data, _ = sock.recvfrom(512)
            except (BlockingIOError, OSError):
                break
            dec = decode_telemetry(data)
            if dec is not None:
                latest_tlm = dec
                last_tlm_t = time.monotonic()

    def send_tune(cfg: PidCfg) -> None:
        nonlocal tune_seq
        tune_seq = (tune_seq + 1) & 0xFFFF
        pkt = build_tune_packet(tune_seq, cfg)
        for _ in range(3):
            try:
                sock.sendto(pkt, target)
            except OSError:
                pass
            time.sleep(0.004)

    stdin_fd = sys.stdin.fileno()
    old_tty = None
    is_tty = os.isatty(stdin_fd)
    if is_tty:
        old_tty = termios.tcgetattr(stdin_fd)
        tty.setcbreak(stdin_fd)

    csv_file = open(csv_path, "w", newline="")
    writer = csv.writer(csv_file)
    writer.writerow([
        "t_s", "phase", "cfg_name", "ang_kp", "rp_kp", "rp_ki", "rp_kd", "d_lpf",
        "cmd_x", "cmd_y", "cmd_z", "roll", "pitch", "yaw", "gx", "gy", "gz",
        "m1", "m2", "m3", "m4", "state", "flags", "rx_pps",
    ])

    t_start = time.monotonic()
    nxt = t_start
    row_n = 0

    def step_tick(phase: str, cfg: PidCfg, x: float, y: float, z: float, ev: int = EV_NONE) -> str | None:
        nonlocal seq, nxt, row_n
        ch = key_pressed(stdin_fd) if is_tty else None
        if ch and any(c in ch for c in (" ", "q", "Q", "\x03", "\x1b")):
            return "USER_KILL"
        pkt = build_control_packet(seq, x, y, z, 0.0, ev)
        seq = (seq + 1) & 0xFFFF
        try:
            sock.sendto(pkt, target)
        except OSError:
            pass
        drain_telemetry()
        now = time.monotonic()
        if latest_tlm is not None:
            writer.writerow([
                f"{now - t_start:.4f}", phase, cfg.name,
                cfg.ang_kp, cfg.rp_kp, cfg.rp_ki, cfg.rp_kd, cfg.d_lpf,
                f"{x:.3f}", f"{y:.3f}", f"{z:.3f}",
                f"{latest_tlm['roll']:.2f}", f"{latest_tlm['pitch']:.2f}", f"{latest_tlm['yaw']:.2f}",
                f"{latest_tlm['gx']:.2f}", f"{latest_tlm['gy']:.2f}", f"{latest_tlm['gz']:.2f}",
                latest_tlm["m1"], latest_tlm["m2"], latest_tlm["m3"], latest_tlm["m4"],
                latest_tlm["state"], latest_tlm["flags"], latest_tlm["rx_pps"],
            ])
            row_n += 1
            if row_n % 25 == 0:
                csv_file.flush()
            if phase.startswith("SWEEP"):
                stats_by_cfg.setdefault(cfg.name, []).append(dict(latest_tlm))
        nxt += PERIOD_S
        rem = nxt - time.monotonic()
        if rem > 0:
            time.sleep(rem)
        else:
            nxt = time.monotonic()
        return None

    def safety_abort_reason(check_armed: bool) -> str | None:
        now = time.monotonic()
        if latest_tlm is None or (now - last_tlm_t) > TLM_TIMEOUT_S:
            return "TELEM_TIMEOUT"
        if abs(latest_tlm["roll"]) > MAX_TILT_DEG or abs(latest_tlm["pitch"]) > MAX_TILT_DEG:
            return f"TILT_{max(abs(latest_tlm['roll']), abs(latest_tlm['pitch'])):.1f}deg"
        if check_armed and latest_tlm["state"] != 1:
            return f"FC_STATE_{latest_tlm['state']}"
        return None

    abort_reason = None
    try:
        # 1. Establish link & wait for fresh telemetry (max 5 s)
        print("Warte auf Telemetrie von Drohne ...", flush=True)
        for _ in range(250):
            r = step_tick("LINK", SWEEP_CONFIGS[0], 0.0, 0.0, 0.0, EV_NONE)
            if r:
                abort_reason = r
                break
            if latest_tlm is not None:
                break
        if not abort_reason and latest_tlm is None:
            abort_reason = "NO_TELEMETRY_FROM_DRONE"

        # 2. Pre-send first config & ARM (5 packets)
        if not abort_reason:
            send_tune(SWEEP_CONFIGS[0])
            print(f"Telemetrie OK (R={latest_tlm['roll']:+.1f}° P={latest_tlm['pitch']:+.1f}° flags={latest_tlm['flags']}). Arme ...", flush=True)
            for i in range(20):
                ev = EV_ARM if i < 6 else EV_NONE
                r = step_tick("ARM", SWEEP_CONFIGS[0], 0.0, 0.0, 0.0, ev)
                if r:
                    abort_reason = r
                    break
                if i >= 10 and latest_tlm and latest_tlm["state"] == 1:
                    break
            if not abort_reason and (latest_tlm is None or latest_tlm["state"] != 1):
                abort_reason = f"ARM_REFUSED_STATE_{latest_tlm['state'] if latest_tlm else 'NONE'}"

        # 3. Ramp up 0 -> thr_target over 2.0 s
        if not abort_reason:
            print(f"ARMED! Rampe Gas 0 -> {thr_target:.2f} (2.0s) ...", flush=True)
            for i in range(100):
                z = thr_target * ((i + 1) / 100.0)
                r = step_tick("RAMP_UP", SWEEP_CONFIGS[0], 0.0, 0.0, z)
                abort_reason = r or safety_abort_reason(True)
                if abort_reason:
                    break

        # 4. Run 6 PID configs
        if not abort_reason:
            n_ticks = int(dwell_s * RATE_HZ)
            t_hold_end = int(4.0 * RATE_HZ)
            t_roll_end = t_hold_end + int(0.6 * RATE_HZ)
            t_settle1_end = t_roll_end + int(2.2 * RATE_HZ)
            t_pitch_end = t_settle1_end + int(0.6 * RATE_HZ)
            for idx, cfg in enumerate(SWEEP_CONFIGS, 1):
                send_tune(cfg)
                print(f"[{idx}/{len(SWEEP_CONFIGS)}] {cfg.name:<10} ang={cfg.ang_kp} kp={cfg.rp_kp} kd={cfg.rp_kd} lpf={cfg.d_lpf:.0f}Hz ...", flush=True)
                for k in range(n_ticks):
                    x, y, phase = 0.0, 0.0, "SWEEP_HOVER"
                    if step_amp > 0.0:
                        if t_hold_end <= k < t_roll_end:
                            x, phase = step_amp, "SWEEP_STEP_R"
                        elif t_settle1_end <= k < t_pitch_end:
                            y, phase = step_amp, "SWEEP_STEP_P"
                    r = step_tick(phase, cfg, x, y, thr_target)
                    abort_reason = r or safety_abort_reason(True)
                    if abort_reason:
                        break
                    if k % 50 == 0 and latest_tlm:
                        print(f"\r   t={k/RATE_HZ:4.1f}s R={latest_tlm['roll']:+5.1f}° P={latest_tlm['pitch']:+5.1f}° M=({latest_tlm['m1']},{latest_tlm['m2']},{latest_tlm['m3']},{latest_tlm['m4']}) pps={latest_tlm['rx_pps']}  ", end="", flush=True)
                print()
                if abort_reason:
                    break

        # 5. Smooth ramp down if finished cleanly
        if not abort_reason:
            print("Sweep fertig -> Rampe Gas -> 0 (1.5s) ...", flush=True)
            for i in range(75):
                z = thr_target * (1.0 - (i + 1) / 75.0)
                if step_tick("RAMP_DN", SWEEP_CONFIGS[-1], 0.0, 0.0, max(0.0, z)):
                    break
    except KeyboardInterrupt:
        abort_reason = "CTRL_C"
    finally:
        seq = send_abort_burst(sock, target, seq)
        csv_file.close()
        sock.close()
        if old_tty is not None:
            termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)

    if abort_reason:
        print(f"\n[ABORT] Grund: {abort_reason} -> 10x ABORT gesendet (DISARMED).", flush=True)
    print_summary(stats_by_cfg, csv_path)
    return 0 if not abort_reason else 2


if __name__ == "__main__":
    raise SystemExit(main())
