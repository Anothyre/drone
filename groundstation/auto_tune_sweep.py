#!/usr/bin/env python3
"""
Standalone offline PID auto-sweep for TOP/GND Flight Controller V3.
Pure Python stdlib - no browser, no bridge.py, no internet needed.

Connects directly to 192.168.4.1:14550 (uplink + TUNE) and 0.0.0.0:14551 (TELM).
Presets:
  - round2 (default): 8 configs (R2_REF_A at start + R2_REF_B at end for drift check) with:
      1. Active Calm-Gate before every config (waits for |gx|,|gy| < 4 dps for 1.0 s, cap 4.0 s)
      2. Zero-net-momentum doublet steps (+step -> -step) to prevent rope pendulum buildup
      3. High-pass detrended hover RMS (HP_R, HP_P) immune to slow rope sway
      4. Pre-step baseline normalization (0.5 s immediately before each doublet)
  - round1: original 6 wide-range discovery configs.

Logs full 50 Hz telemetry to logs/sweep_YYYYMMDD_HHMMSS.csv and prints a composite scorecard.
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

CTRL_STRUCT = struct.Struct("<IHIffffB")           # 27 B + 2 B CRC16 = 29 B
TUNE_STRUCT = struct.Struct("<IH10f")              # 46 B + 2 B CRC16 = 48 B
TELM_STRUCT = struct.Struct("<IHI4f3f3f4f4HBBHH")  # 80 B

EV_NONE = 0
EV_ARM = 4
EV_ABORT = 12

RATE_HZ = 50
PERIOD_S = 1.0 / RATE_HZ
TELEM_PORT = 14551
MAX_TILT_DEG = 40.0
TLM_TIMEOUT_S = 1.0

# Active Calm-Gate parameters
CALM_GYRO_DPS = 4.0
CALM_MIN_TICKS = int(1.5 * RATE_HZ)   # minimum settle before checking
CALM_HOLD_TICKS = int(1.0 * RATE_HZ)  # must stay calm for 1.0 s straight
CALM_MAX_TICKS = int(4.0 * RATE_HZ)   # hard cap so a windy rope never stalls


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


ROUND1_CONFIGS: list[PidCfg] = [
    PidCfg("BASE_SOFT", 4.5, 0.0010, 0.0, 0.000035, 16.0),
    PidCfg("MID_BAL",   4.5, 0.0014, 0.0, 0.000045, 16.0),
    PidCfg("HIGH_PD",   4.5, 0.0018, 0.0, 0.000055, 16.0),
    PidCfg("LOW_D",     4.5, 0.0014, 0.0, 0.000025, 16.0),
    PidCfg("LPF_12",    4.5, 0.0014, 0.0, 0.000045, 12.0),
    PidCfg("SOFT_ANG",  3.5, 0.0014, 0.0, 0.000045, 16.0),
]

ROUND2_CONFIGS: list[PidCfg] = [
    PidCfg("R2_REF_A",  4.5, 0.0014, 0.0000, 0.000045, 12.0, yaw_kp=0.0030, yaw_ki=0.0000),
    PidCfg("R2_ANG40",  4.0, 0.0014, 0.0000, 0.000045, 12.0, yaw_kp=0.0030, yaw_ki=0.0000),
    PidCfg("R2_ANG35",  3.5, 0.0014, 0.0000, 0.000045, 12.0, yaw_kp=0.0030, yaw_ki=0.0000),
    PidCfg("R2_CRISP",  4.5, 0.0015, 0.0000, 0.000050, 12.0, yaw_kp=0.0040, yaw_ki=0.0000),
    PidCfg("R2_SMOOTH", 4.0, 0.0012, 0.0000, 0.000042, 10.0, yaw_kp=0.0025, yaw_ki=0.0000),
    PidCfg("R2_D55",    4.0, 0.0014, 0.0000, 0.000055, 12.0, yaw_kp=0.0035, yaw_ki=0.0000),
    PidCfg("R2_WITH_I", 4.0, 0.0014, 0.0004, 0.000045, 12.0, yaw_kp=0.0030, yaw_ki=0.0010),
    PidCfg("R2_REF_B",  4.5, 0.0014, 0.0000, 0.000045, 12.0, yaw_kp=0.0030, yaw_ki=0.0000),
]

PRESETS = {
    "round1": ROUND1_CONFIGS,
    "round2": ROUND2_CONFIGS,
}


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


def _rms(vals: list[float]) -> float:
    if not vals:
        return 0.0
    m = sum(vals) / len(vals)
    return math.sqrt(sum((v - m) ** 2 for v in vals) / len(vals))


def _hp_rms(vals: list[float], alpha: float = 0.15) -> float:
    """1st-order EMA high-pass RMS (alpha=0.15 @ 50 Hz ~ 1.4 Hz cutoff) separating fast PID jitter from slow rope sway."""
    if len(vals) < 3:
        return 0.0
    ema = vals[0]
    hp = []
    for v in vals:
        ema += alpha * (v - ema)
        hp.append(v - ema)
    # Skip first 10 ticks of EMA warmup
    trimmed = hp[10:] if len(hp) > 20 else hp
    return math.sqrt(sum(h * h for h in trimmed) / len(trimmed))


def compute_cfg_metrics(entries: list[tuple[str, dict]], step_amp: float, target_deg: float) -> dict:
    # Exclude SWEEP_CALM ticks from all metrics!
    active = [(ph, s) for ph, s in entries if ph != "SWEEP_CALM"]
    calm_ticks = sum(1 for ph, _ in entries if ph == "SWEEP_CALM")
    hov = [s for ph, s in active if ph == "SWEEP_HOVER"]
    if not hov:
        hov = [s for _, s in active]

    hov_r = _rms([s["roll"] for s in hov])
    hov_p = _rms([s["pitch"] for s in hov])
    hp_r = _hp_rms([s["roll"] for s in hov])
    hp_p = _hp_rms([s["pitch"] for s in hov])
    gy_hov = _rms([s["gy"] for s in hov])
    sp_hov = sum(
        max(s["m1"], s["m2"], s["m3"], s["m4"]) - min(s["m1"], s["m2"], s["m3"], s["m4"])
        for s in hov
    ) / len(hov) if hov else 0.0

    def doublet_metrics(pos_phase: str, neg_phase: str, settle_phase: str, axis: str) -> tuple[float, float]:
        pos_idxs = [i for i, (ph, _) in enumerate(active) if ph == pos_phase]
        if not pos_idxs:
            return 0.0, 0.0
        i0 = pos_idxs[0]
        # Pre-step baseline: 0.5 s (25 ticks) immediately before the +step starts
        pre_slice = active[max(0, i0 - 25):i0]
        base = (
            sum(s[axis] for _, s in pre_slice) / len(pre_slice)
            if pre_slice
            else active[i0][1][axis]
        )
        i_pos_end = pos_idxs[-1] + 1
        pos_deltas = [active[i][1][axis] - base for i in range(i0, min(len(active), i_pos_end + 8))]
        pk = max(pos_deltas, key=abs) if pos_deltas else 0.0
        sgn = 1.0 if pk >= 0 else -1.0

        # Back-overshoot after the -step (or +step in round1) finishes
        neg_idxs = [i for i, (ph, _) in enumerate(active) if ph == neg_phase]
        if neg_idxs:
            i_end = neg_idxs[-1] + 1
            rec_sgn = -sgn  # after negative leg returns to 0, overshoot is in +sgn direction
        else:
            i_end = i_pos_end
            rec_sgn = sgn

        settle_vals = [
            (s[axis] - base) * rec_sgn
            for ph, s in active[i_end:min(len(active), i_end + 80)]
            if ph == settle_phase
        ]
        back_os = min(settle_vals) if settle_vals else 0.0
        return pk, back_os

    r_pk, r_os = doublet_metrics("SWEEP_STEP_R+", "SWEEP_STEP_R-", "SWEEP_SETTLE_R", "roll")
    if r_pk == 0.0:
        r_pk, r_os = doublet_metrics("SWEEP_STEP_R", "", "SWEEP_SETTLE_R", "roll")
    p_pk, p_os = doublet_metrics("SWEEP_STEP_P+", "SWEEP_STEP_P-", "SWEEP_SETTLE_P", "pitch")
    if p_pk == 0.0:
        p_pk, p_os = doublet_metrics("SWEEP_STEP_P", "", "SWEEP_SETTLE_P", "pitch")

    yaw_vals = [s["gz"] for ph, s in active if ph in ("SWEEP_STEP_Y+", "SWEEP_STEP_Y-", "SWEEP_STEP_Y")]
    gz_pk = max(yaw_vals, key=abs) if yaw_vals else 0.0

    sat_lo = sum(1 for _, s in active if min(s["m1"], s["m2"], s["m3"], s["m4"]) <= 1055)
    sat_hi = sum(1 for _, s in active if max(s["m1"], s["m2"], s["m3"], s["m4"]) >= 1715)

    if step_amp > 0.0:
        score = (
            (hp_r + hp_p) * 3.0
            + (abs(r_os) + abs(p_os)) * 0.4
            + (sp_hov / 200.0)
            + abs(abs(r_pk) - target_deg) * 0.15
            + abs(abs(p_pk) - target_deg) * 0.15
        )
    else:
        score = (hp_r + hp_p) * 3.0 + (sp_hov / 200.0)

    return {
        "n": len(active),
        "calm_s": calm_ticks / RATE_HZ,
        "hov_r": hov_r,
        "hov_p": hov_p,
        "hp_r": hp_r,
        "hp_p": hp_p,
        "gy_hov": gy_hov,
        "sp_hov": sp_hov,
        "r_pk": r_pk,
        "r_os": r_os,
        "p_pk": p_pk,
        "p_os": p_os,
        "gz_pk": gz_pk,
        "sat_lo": sat_lo,
        "sat_hi": sat_hi,
        "score": score,
    }


def print_summary(stats_by_cfg: dict[str, list[tuple[str, dict]]], csv_path: Path, step_amp: float, target_deg: float) -> None:
    print("\n\n=== AUTO-SWEEP SCORECARD (pendel-bereinigt via HP-RMS + Pre-Step Baseline) ===")
    if not stats_by_cfg:
        print("Keine aktiven Messdaten gesammelt.")
        print(f"CSV: {csv_path}")
        return

    metrics_by_name: dict[str, dict] = {}
    rows_out = []
    for name, entries in stats_by_cfg.items():
        if not any(ph != "SWEEP_CALM" for ph, _ in entries):
            continue
        m = compute_cfg_metrics(entries, step_amp, target_deg)
        metrics_by_name[name] = m
        rows_out.append((m["score"], name, m))

    rows_out.sort(key=lambda x: x[0])
    print(f"{'RK':<3} {'CONFIG':<10} {'CALM':>4} | {'HP_R':>5} {'HP_P':>5} {'HOV_R':>5} {'HOV_P':>5} {'GY':>4} {'SP':>5} | {'R_PK':>6} {'R_OS':>6} | {'P_PK':>6} {'P_OS':>6} | {'SL/SH':>5} | {'SCORE':>5}")
    for i, (sc, name, m) in enumerate(rows_out, 1):
        print(
            f"{i:<3} {name:<10} {m['calm_s']:>3.1f}s | "
            f"{m['hp_r']:>4.2f}° {m['hp_p']:>4.2f}° {m['hov_r']:>4.2f}° {m['hov_p']:>4.2f}° "
            f"{m['gy_hov']:>4.1f} {m['sp_hov']:>4.0f}u | "
            f"{m['r_pk']:>+5.1f}° {m['r_os']:>+5.1f}° | {m['p_pk']:>+5.1f}° {m['p_os']:>+5.1f}° | "
            f"{m['sat_lo']:>2}/{m['sat_hi']:<2} | {sc:>5.2f}"
        )

    if "R2_REF_A" in metrics_by_name and "R2_REF_B" in metrics_by_name:
        a, b = metrics_by_name["R2_REF_A"], metrics_by_name["R2_REF_B"]
        d_hp = (b["hp_r"] + b["hp_p"]) - (a["hp_r"] + a["hp_p"])
        d_hov = (b["hov_r"] + b["hov_p"]) - (a["hov_r"] + a["hov_p"])
        d_sp = b["sp_hov"] - a["sp_hov"]
        print(
            f"\nDRIFT CHECK (R2_REF_A -> R2_REF_B): "
            f"dHP={d_hp:+.2f}°  dHOV={d_hov:+.2f}°  dSP={d_sp:+.0f}us  "
            f"({'SAUBER' if abs(d_hp) < 0.25 else 'DRIFT ERKANNT'})"
        )

    print(f"CSV gespeichert: {csv_path}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Standalone offline PID sweep for Drone V3")
    ap.add_argument("--preset", choices=sorted(PRESETS.keys()), default="round2", help="Config preset (default: round2)")
    ap.add_argument("--target", default="192.168.4.1:14550", help="Drone IP:port (default 192.168.4.1:14550)")
    ap.add_argument("--throttle", type=float, default=0.30, help="Target sweep throttle 0.15..0.45 (default 0.30)")
    ap.add_argument("--step", type=float, default=0.28, help="Mini stick step 0.0..0.35 (default 0.28; 0=no pulses)")
    ap.add_argument("--yaw-step", type=float, default=0.25, help="Gentle Yaw doublet 0.0..0.35 (default 0.25; 0=off)")
    ap.add_argument("--no-prompt", action="store_true", help="Skip Enter confirmation before arming")
    args = ap.parse_args()

    configs = PRESETS[args.preset]
    host, _, port_s = args.target.partition(":")
    target = (host.strip(), int(port_s or 14550))
    thr_target = clamp(args.throttle, 0.15, 0.45)
    step_amp = clamp(args.step, 0.0, 0.35)
    yaw_amp = clamp(args.yaw_step, 0.0, 0.35)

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

    print(f"=== Drone V3 Offline PID Auto-Sweep ({args.preset}) ===")
    print(f"Ziel: {target[0]}:{target[1]} | Thr: {thr_target:.2f} | Step: {step_amp:.2f} | YawStep: {yaw_amp:.2f} | Configs: {len(configs)}")
    print("Anti-Pendel aktiv: Calm-Gate (max 4s) + Doublets (+/-) + Ref A/B Drift-Check + HP-RMS")
    print("NOT-AUS jederzeit: SPACE, q oder Ctrl+C")
    print(f"CSV: {csv_path}")

    if not args.no_prompt:
        input("\nRig frei, Abstand >= 2m, Akku dran? [Enter] startet den Sweep (Ctrl+C bricht ab) ... ")

    seq = 0
    tune_seq = 0
    latest_tlm: dict | None = None
    last_tlm_t = 0.0
    stats_by_cfg: dict[str, list[tuple[str, dict]]] = {}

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
        "cmd_x", "cmd_y", "cmd_z", "cmd_yaw", "roll", "pitch", "yaw", "gx", "gy", "gz",
        "m1", "m2", "m3", "m4", "state", "flags", "rx_pps",
    ])

    t_start = time.monotonic()
    nxt = t_start
    row_n = 0

    def step_tick(phase: str, cfg: PidCfg, x: float, y: float, z: float, yaw: float = 0.0, ev: int = EV_NONE) -> str | None:
        nonlocal seq, nxt, row_n
        ch = key_pressed(stdin_fd) if is_tty else None
        if ch and any(c in ch for c in (" ", "q", "Q", "\x03", "\x1b")):
            return "USER_KILL"
        pkt = build_control_packet(seq, x, y, z, yaw, ev)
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
                f"{x:.3f}", f"{y:.3f}", f"{z:.3f}", f"{yaw:.3f}",
                f"{latest_tlm['roll']:.2f}", f"{latest_tlm['pitch']:.2f}", f"{latest_tlm['yaw']:.2f}",
                f"{latest_tlm['gx']:.2f}", f"{latest_tlm['gy']:.2f}", f"{latest_tlm['gz']:.2f}",
                latest_tlm["m1"], latest_tlm["m2"], latest_tlm["m3"], latest_tlm["m4"],
                latest_tlm["state"], latest_tlm["flags"], latest_tlm["rx_pps"],
            ])
            row_n += 1
            if row_n % 25 == 0:
                csv_file.flush()
            if phase.startswith("SWEEP"):
                stats_by_cfg.setdefault(cfg.name, []).append((phase, dict(latest_tlm)))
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
            r = step_tick("LINK", configs[0], 0.0, 0.0, 0.0)
            if r:
                abort_reason = r
                break
            if latest_tlm is not None:
                break
        if not abort_reason and latest_tlm is None:
            abort_reason = "NO_TELEMETRY_FROM_DRONE"

        # 2. Pre-send first config & ARM (6 packets)
        if not abort_reason:
            send_tune(configs[0])
            print(f"Telemetrie OK (R={latest_tlm['roll']:+.1f}° P={latest_tlm['pitch']:+.1f}° flags={latest_tlm['flags']}). Arme ...", flush=True)
            for i in range(20):
                ev = EV_ARM if i < 6 else EV_NONE
                r = step_tick("ARM", configs[0], 0.0, 0.0, 0.0, 0.0, ev)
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
                r = step_tick("RAMP_UP", configs[0], 0.0, 0.0, z)
                abort_reason = r or safety_abort_reason(True)
                if abort_reason:
                    break

        # 4. Run preset configs
        if not abort_reason:
            # Build phase schedule per config
            schedule: list[tuple[str, float, float, float]] = []
            if args.preset == "round2":
                schedule.extend([("SWEEP_HOVER", 0.0, 0.0, 0.0)] * int(3.0 * RATE_HZ))
                if step_amp > 0.0:
                    schedule.extend([("SWEEP_STEP_R+", step_amp, 0.0, 0.0)] * int(0.8 * RATE_HZ))
                    schedule.extend([("SWEEP_STEP_R-", -step_amp, 0.0, 0.0)] * int(0.8 * RATE_HZ))
                    schedule.extend([("SWEEP_SETTLE_R", 0.0, 0.0, 0.0)] * int(1.8 * RATE_HZ))
                    schedule.extend([("SWEEP_STEP_P+", 0.0, step_amp, 0.0)] * int(0.8 * RATE_HZ))
                    schedule.extend([("SWEEP_STEP_P-", 0.0, -step_amp, 0.0)] * int(0.8 * RATE_HZ))
                    schedule.extend([("SWEEP_SETTLE_P", 0.0, 0.0, 0.0)] * int(1.8 * RATE_HZ))
                if yaw_amp > 0.0:
                    schedule.extend([("SWEEP_STEP_Y+", 0.0, 0.0, yaw_amp)] * int(0.6 * RATE_HZ))
                    schedule.extend([("SWEEP_STEP_Y-", 0.0, 0.0, -yaw_amp)] * int(0.6 * RATE_HZ))
                    schedule.extend([("SWEEP_SETTLE_Y", 0.0, 0.0, 0.0)] * int(0.8 * RATE_HZ))
            else:
                schedule.extend([("SWEEP_HOVER", 0.0, 0.0, 0.0)] * int(4.0 * RATE_HZ))
                if step_amp > 0.0:
                    schedule.extend([("SWEEP_STEP_R", step_amp, 0.0, 0.0)] * int(0.6 * RATE_HZ))
                    schedule.extend([("SWEEP_SETTLE_R", 0.0, 0.0, 0.0)] * int(2.2 * RATE_HZ))
                    schedule.extend([("SWEEP_STEP_P", 0.0, step_amp, 0.0)] * int(0.6 * RATE_HZ))
                    schedule.extend([("SWEEP_SETTLE_P", 0.0, 0.0, 0.0)] * int(2.6 * RATE_HZ))

            for idx, cfg in enumerate(configs, 1):
                send_tune(cfg)
                print(
                    f"[{idx}/{len(configs)}] {cfg.name:<10} ang={cfg.ang_kp} kp={cfg.rp_kp} ki={cfg.rp_ki} "
                    f"kd={cfg.rp_kd} lpf={cfg.d_lpf:.0f}Hz ykp={cfg.yaw_kp}",
                    flush=True,
                )
                # Active Calm-Gate (wait until rope stops swinging before measuring!)
                calm_streak = 0
                for c_k in range(CALM_MAX_TICKS):
                    r = step_tick("SWEEP_CALM", cfg, 0.0, 0.0, thr_target, 0.0)
                    abort_reason = r or safety_abort_reason(True)
                    if abort_reason:
                        break
                    if latest_tlm and abs(latest_tlm["gx"]) < CALM_GYRO_DPS and abs(latest_tlm["gy"]) < CALM_GYRO_DPS:
                        calm_streak += 1
                    else:
                        calm_streak = 0
                    if c_k + 1 >= CALM_MIN_TICKS and calm_streak >= CALM_HOLD_TICKS:
                        break
                    if c_k % 25 == 0 and latest_tlm:
                        print(f"\r   [CALM {c_k/RATE_HZ:3.1f}s] gx={latest_tlm['gx']:+5.1f} gy={latest_tlm['gy']:+5.1f}   ", end="", flush=True)
                if abort_reason:
                    print()
                    break

                # Measurement schedule
                for k, (phase, x, y, yaw) in enumerate(schedule):
                    r = step_tick(phase, cfg, x, y, thr_target, yaw)
                    abort_reason = r or safety_abort_reason(True)
                    if abort_reason:
                        break
                    if k % 50 == 0 and latest_tlm:
                        print(
                            f"\r   [{phase:<14} {k/RATE_HZ:4.1f}s] R={latest_tlm['roll']:+5.1f}° P={latest_tlm['pitch']:+5.1f}° "
                            f"M=({latest_tlm['m1']},{latest_tlm['m2']},{latest_tlm['m3']},{latest_tlm['m4']}) pps={latest_tlm['rx_pps']}  ",
                            end="",
                            flush=True,
                        )
                print()
                if abort_reason:
                    break

        # 5. Smooth ramp down if finished cleanly
        if not abort_reason:
            print("Sweep fertig -> Rampe Gas -> 0 (1.5s) ...", flush=True)
            for i in range(75):
                z = thr_target * (1.0 - (i + 1) / 75.0)
                if step_tick("RAMP_DN", configs[-1], 0.0, 0.0, max(0.0, z)):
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
    target_deg = step_amp * 25.0
    print_summary(stats_by_cfg, csv_path, step_amp, target_deg)
    return 0 if not abort_reason else 2


if __name__ == "__main__":
    raise SystemExit(main())
