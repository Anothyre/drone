"""Standalone localhost mock ESP32-S3 drone simulator for groundstation testing.

Listens for 29-byte control packets on UDP 14550, validates CRC-16-IBM,
enforces a 500 ms link-loss failsafe, and streams 80-byte binary TELM packets
back to the last valid uplink sender IP on UDP 14551 at 50 Hz.

Run with:
    py -3.12 groundstation/mock_drone.py
    py -3.12 groundstation/boden.py --host 127.0.0.1
"""

from __future__ import annotations

import argparse
import math
import socket
import struct
import time
from typing import Optional, Tuple

CTRL_MAGIC = 0x44524F4E  # "DRON"
CTRL_STRUCT = struct.Struct("<I H I f f f f B H")
assert CTRL_STRUCT.size == 29

TELEM_MAGIC = 0x54454C4D  # "TELM"
TELEM_STRUCT = struct.Struct("<I H I 4f 3f 3f 4f 4H B B H H")
assert TELEM_STRUCT.size == 80

EVENT_ARM_CMD = 4
EVENT_ABORT_CMD = 12
EVENT_LAND_CMD = 14

STATE_DISARMED = 0
STATE_ARMED = 1
STATE_CALIBRATING = 2
STATE_FAILSAFE = 3

FLAG_IMU_OK = 1 << 0
FLAG_BARO_OK = 1 << 1
FLAG_RC_ALIVE = 1 << 2
FLAG_ON_BATT = 1 << 3
FLAG_GPS_FIX = 1 << 4
FLAG_WIFI_ON = 1 << 5
FLAG_NDOF_MODE = 1 << 6


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def euler_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> Tuple[float, float, float, float]:
    cr = math.cos(math.radians(roll_deg) * 0.5)
    sr = math.sin(math.radians(roll_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qw, qx, qy, qz


def parse_control_packet(data: bytes) -> Optional[Tuple[int, int, float, float, float, float, int]]:
    if len(data) != CTRL_STRUCT.size:
        return None
    magic, seq, ts_ms, x, y, z, yaw, mode, rx_crc = CTRL_STRUCT.unpack(data)
    if magic != CTRL_MAGIC:
        return None
    expected = crc16_ibm(data[:27] + b"\x00\x00")
    if rx_crc != expected:
        return None
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z) and math.isfinite(yaw)):
        return None
    return (
        seq,
        ts_ms,
        clamp(x, -1.0, 1.0),
        clamp(y, -1.0, 1.0),
        clamp(z, 0.0, 1.0),
        clamp(yaw, -1.0, 1.0),
        mode,
    )


def build_telemetry_packet(
    seq: int,
    ts_ms: int,
    quat: Tuple[float, float, float, float],
    gyro_dps: Tuple[float, float, float],
    euler_deg: Tuple[float, float, float],
    baro_alt_m: float,
    baro_temp_c: float,
    batt_v: float,
    curr_a: float,
    motors_us: Tuple[int, int, int, int],
    state: int,
    flags: int,
    rc_rx_pps: int,
) -> bytes:
    qw, qx, qy, qz = quat
    gx, gy, gz = gyro_dps
    roll_deg, pitch_deg, yaw_deg = euler_deg
    m1, m2, m3, m4 = (int(clamp(m, 1000, 2000)) for m in motors_us)

    body_with_zero_crc = TELEM_STRUCT.pack(
        TELEM_MAGIC,
        seq & 0xFFFF,
        ts_ms & 0xFFFFFFFF,
        qw, qx, qy, qz,
        gx, gy, gz,
        roll_deg, pitch_deg, yaw_deg,
        baro_alt_m, baro_temp_c, batt_v, curr_a,
        m1, m2, m3, m4,
        state & 0xFF,
        flags & 0xFF,
        rc_rx_pps & 0xFFFF,
        0,
    )
    crc = crc16_ibm(body_with_zero_crc[:78] + b"\x00\x00")
    return body_with_zero_crc[:78] + struct.pack("<H", crc)


def main() -> None:
    parser = argparse.ArgumentParser(description="Mock ESP32-S3 quadcopter UDP simulator")
    parser.add_argument("--bind", default="127.0.0.1", help="Bind IP (default: 127.0.0.1)")
    parser.add_argument("--ctrl-port", type=int, default=14550, help="Uplink listen port (default: 14550)")
    parser.add_argument("--telem-port", type=int, default=14551, help="Downlink target port (default: 14551)")
    parser.add_argument("--hz", type=float, default=50.0, help="Telemetry send rate in Hz (default: 50)")
    args = parser.parse_args()

    rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx_sock.bind((args.bind, args.ctrl_port))
    rx_sock.setblocking(False)

    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    print(f"Mock Drone listening on {args.bind}:{args.ctrl_port} -> telemetry UDP {args.telem_port} ({args.hz:.0f} Hz)")

    t0 = time.monotonic()
    last_loop = t0
    next_tick = t0
    period_s = 1.0 / max(1.0, args.hz)

    last_sender_ip: Optional[str] = None
    last_rx_time = 0.0
    rc_alive = False
    rx_ok_window = 0
    rx_bad_total = 0
    rc_rx_pps = 0
    pps_window_start = t0

    cmd_roll = 0.0
    cmd_pitch = 0.0
    cmd_z = 0.0
    cmd_yaw = 0.0

    state = STATE_DISARMED
    telem_seq = 0

    roll_deg = 0.0
    pitch_deg = 0.0
    yaw_deg = 0.0
    baro_alt_m = 0.0
    batt_rest_v = 16.20
    last_print = 0.0

    try:
        while True:
            now = time.monotonic()
            dt = clamp(now - last_loop, 0.0, 0.1)
            last_loop = now

            # Drain incoming control packets
            while True:
                try:
                    data, addr = rx_sock.recvfrom(256)
                except BlockingIOError:
                    break
                parsed = parse_control_packet(data)
                if parsed is None:
                    rx_bad_total += 1
                    continue

                _, _, cmd_roll, cmd_pitch, cmd_z, cmd_yaw, mode = parsed
                last_sender_ip = addr[0]
                last_rx_time = now
                rc_alive = True
                rx_ok_window += 1

                if mode == EVENT_ABORT_CMD:
                    state = STATE_DISARMED
                    cmd_z = 0.0
                elif mode == EVENT_ARM_CMD:
                    if cmd_z <= 0.02:
                        state = STATE_ARMED
                elif mode == EVENT_LAND_CMD:
                    if state == STATE_ARMED:
                        cmd_z = min(cmd_z, 0.15)

            # 500 ms link-loss failsafe
            if rc_alive and (now - last_rx_time >= 0.5):
                rc_alive = False
                cmd_roll = 0.0
                cmd_pitch = 0.0
                cmd_z = 0.0
                cmd_yaw = 0.0
                if state == STATE_ARMED:
                    state = STATE_FAILSAFE

            if now - pps_window_start >= 1.0:
                rc_rx_pps = rx_ok_window
                rx_ok_window = 0
                pps_window_start = now

            # Simple simulated dynamics
            armed = (state == STATE_ARMED)
            target_roll = (cmd_roll * 28.0) if armed else (math.sin(now * 0.7) * 1.2)
            target_pitch = (cmd_pitch * 28.0) if armed else (math.cos(now * 0.5) * 0.8)
            yaw_rate = (cmd_yaw * 90.0) if armed else 0.0

            prev_roll = roll_deg
            prev_pitch = pitch_deg
            alpha = clamp(dt * 8.0, 0.0, 1.0)
            roll_deg += (target_roll - roll_deg) * alpha
            pitch_deg += (target_pitch - pitch_deg) * alpha
            yaw_deg = (yaw_deg + yaw_rate * dt + 180.0) % 360.0 - 180.0

            gx_dps = (roll_deg - prev_roll) / max(dt, 1e-3)
            gy_dps = (pitch_deg - prev_pitch) / max(dt, 1e-3)
            gz_dps = yaw_rate

            if armed:
                target_alt = max(0.0, (cmd_z - 0.30) * 8.0)
                baro_alt_m += (target_alt - baro_alt_m) * clamp(dt * 1.5, 0.0, 1.0)
            else:
                baro_alt_m *= max(0.0, 1.0 - dt * 2.5)

            # Motor mix (1000 disarmed, 1100..2000 armed)
            if armed:
                base = 1100.0 + cmd_z * 850.0
                r_mix = cmd_roll * 120.0
                p_mix = cmd_pitch * 120.0
                y_mix = cmd_yaw * 90.0
                motors_us = (
                    int(clamp(base + r_mix + p_mix - y_mix, 1100, 2000)),
                    int(clamp(base - r_mix + p_mix + y_mix, 1100, 2000)),
                    int(clamp(base - r_mix - p_mix - y_mix, 1100, 2000)),
                    int(clamp(base + r_mix - p_mix + y_mix, 1100, 2000)),
                )
                curr_a = 0.6 + (cmd_z ** 1.6) * 28.0
            else:
                motors_us = (1000, 1000, 1000, 1000)
                curr_a = 0.38 + 0.03 * math.sin(now * 2.0)

            batt_rest_v = max(13.6, batt_rest_v - curr_a * dt * 0.00015)
            batt_v = batt_rest_v - curr_a * 0.032
            baro_temp_c = 27.5 + 0.2 * math.sin(now * 0.1)

            flags = FLAG_IMU_OK | FLAG_BARO_OK | FLAG_ON_BATT | FLAG_WIFI_ON
            if rc_alive:
                flags |= FLAG_RC_ALIVE

            if last_sender_ip is not None:
                pkt = build_telemetry_packet(
                    seq=telem_seq,
                    ts_ms=int((now - t0) * 1000),
                    quat=euler_deg_to_quat(roll_deg, pitch_deg, yaw_deg),
                    gyro_dps=(gx_dps, gy_dps, gz_dps),
                    euler_deg=(roll_deg, pitch_deg, yaw_deg),
                    baro_alt_m=baro_alt_m,
                    baro_temp_c=baro_temp_c,
                    batt_v=batt_v,
                    curr_a=curr_a,
                    motors_us=motors_us,
                    state=state,
                    flags=flags,
                    rc_rx_pps=rc_rx_pps,
                )
                tx_sock.sendto(pkt, (last_sender_ip, args.telem_port))
                telem_seq = (telem_seq + 1) & 0xFFFF

            if now - last_print >= 0.5:
                st_names = ("DISARMED", "ARMED", "CALIB", "FAILSAFE")
                target = f"{last_sender_ip}:{args.telem_port}" if last_sender_ip else "waiting"
                print(
                    f"\r[{st_names[state]:<8}] rc={rc_rx_pps:2d}pps bad={rx_bad_total} "
                    f"tx={target:<21} R={roll_deg:+5.1f} P={pitch_deg:+5.1f} Y={yaw_deg:+6.1f} "
                    f"V={batt_v:4.2f} I={curr_a:4.1f}A M={motors_us}".ljust(125),
                    end="",
                    flush=True,
                )
                last_print = now

            next_tick += period_s
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()

    except KeyboardInterrupt:
        print("\nStopping Mock Drone...")
    finally:
        rx_sock.close()
        tx_sock.close()


if __name__ == "__main__":
    main()
