#!/usr/bin/env python3
"""
Mock TOP/GND flight controller - checks the uplink the way udp_link.cpp does.  Stdlib only.

    py -3.12 mock_drone.py                 listens on 127.0.0.1:14550

Validates length / magic / CRC-16-IBM / finiteness / ranges, counts lost packets,
mirrors the 500 ms firmware failsafe and reports any interlock violation (z > 0 while disarmed).
"""
import argparse, math, socket, struct, time

MAGIC = 0x44524F4E
NAMES = {0: "-", 4: "ARM", 5: "TAKEOFF", 8: "STABILIZE", 9: "ALT_HOLD", 12: "ABORT", 14: "LAND"}


def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def parse(data: bytes):
    """-> (fields, None) or (None, reason)"""
    if len(data) != 29:
        return None, f"len {len(data)}"
    magic, seq, ts, x, y, z, yaw, mode, crc = struct.unpack("<IHIffffBH", data)
    if magic != MAGIC:
        return None, "magic"
    if crc16_ibm(data[:27] + b"\x00\x00") != crc:
        return None, "crc"
    if not all(map(math.isfinite, (x, y, z, yaw))):
        return None, "non-finite"
    if not (-1 <= x <= 1 and -1 <= y <= 1 and 0 <= z <= 1 and -1 <= yaw <= 1):
        return None, "range"
    return (seq, ts, x, y, z, yaw, mode), None


def bar(v, lo, hi, w=11):
    n = int(round((v - lo) / (hi - lo) * (w - 1)))
    return "".join("#" if i == n else "." for i in range(w))


def say(msg):
    print("\r" + f"{time.strftime('%H:%M:%S')}  {msg}".ljust(118))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=14550)
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind((a.bind, a.port))
    s.settimeout(0.05)
    say(f"mock drone listening on {a.bind}:{a.port}  (Ctrl+C to stop)")

    ok = bad = lost = viol = n = 0
    last_seq, last_rx, prev_mode = None, 0.0, 0
    armed, failsafe, hz = False, True, 0.0
    cur = (0, 0, 0.0, 0.0, 0.0, 0.0, 0)
    t_rate = t_print = time.perf_counter()

    while True:
        try:
            data, _ = s.recvfrom(256)
        except (socket.timeout, ConnectionResetError):
            data = None
        now = time.perf_counter()

        if data is not None:
            pkt, why = parse(data)
            if pkt is None:
                bad += 1
                say(f"REJECTED packet ({why})")
            else:
                seq, _, x, y, z, yaw, mode = cur = pkt
                if last_seq is not None:
                    gap = (seq - last_seq) & 0xFFFF
                    if 1 < gap < 1000:
                        lost += gap - 1
                last_seq, last_rx, ok, n = seq, now, ok + 1, n + 1
                if failsafe:
                    failsafe = False
                    say("link up")
                if mode and mode != prev_mode:                  # event edge (5x repeat collapses to one)
                    if mode == 4:
                        armed = z == 0.0
                        say("ARM accepted" if armed else "ARM REJECTED - throttle not zero")
                    elif mode == 12:
                        armed = False
                        say("ABORT - motors killed, disarmed")
                    else:
                        say(f"event {NAMES.get(mode, '?')} ({mode})")
                prev_mode = mode
                if not armed and z > 0.0:
                    viol += 1
                    if viol == 1:
                        say("!! INTERLOCK VIOLATION: z > 0 while disarmed")

        if not failsafe and now - last_rx > 0.5:
            failsafe = True
            say("FAILSAFE - no packets for 500 ms, sticks zeroed")

        if now - t_rate >= 1.0:
            hz, n, t_rate = n / (now - t_rate), 0, now
        if now - t_print >= 0.1:
            t_print = now
            seq, _, x, y, z, yaw, mode = cur
            state = "FAILSAFE" if failsafe else "ARMED   " if armed else "SAFE    "
            print(f"\r{state} {hz:5.1f}Hz seq {seq:5d} | R[{bar(x, -1, 1)}] P[{bar(y, -1, 1)}] "
                  f"Y[{bar(yaw, -1, 1)}] Z[{bar(z, 0, 1)}] {z * 100:3.0f}% | ok {ok} lost {lost} bad {bad} viol {viol}  ",
                  end="", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nstopped")
