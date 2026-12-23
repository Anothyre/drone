#!/usr/bin/env python3
"""Interactive Stage 2 ESC/motor bench console with instant Spacebar emergency kill."""

from __future__ import annotations

import argparse
import msvcrt
import sys
import threading
import time

import serial


def print_help() -> None:
    print(
        "\n=== Stage 2 Motor Bench Console ===\n"
        "  [SPACE] / [x] / [0] : NOT-AUS (sofort !STOP -> DISARM + 1000 us auf allen 4 Motoren)\n"
        "  [Shift + A]         : ARM (!ARM 1 -> M1-M4 scharf, 1000 us Leerlauf, Cap 20%)\n"
        "  [Shift + C]         : ESC-Kalibrierung (!CAL -> 2000 us High, NUR ohne Akku!)\n"
        "  [1] [2] [3] [4]     : Einzelmotor-Impuls (!PULSE 1-4, 2 s mit sanfter Rampe)\n"
        "  [+] / [-]           : Bench-Gas +/- 2% (Bereich 6% bis max 20%)\n"
        "  [p]                 : Akku-Spannung, Sensoren & Motor-Status anzeigen\n"
        "  [h]                 : Hilfe anzeigen\n"
        "  [q]                 : DISARM + Beenden\n"
    )


def reader_worker(ser: serial.Serial, stop_evt: threading.Event) -> None:
    buf = bytearray()
    while not stop_evt.is_set():
        try:
            chunk = ser.read(256)
        except Exception as exc:
            if not stop_evt.is_set():
                print(f"\n[SERIAL ERROR] {exc}")
            break
        if not chunk:
            continue
        buf.extend(chunk)
        while b"\n" in buf:
            raw_line, _, rest = buf.partition(b"\n")
            buf = bytearray(rest)
            line = raw_line.decode("utf-8", errors="replace").strip()
            if not line or line.startswith(("IMU,", "ENV,", "MOT,", "MAG,", "GPS,")):
                continue
            print(line)


def main() -> int:
    parser = argparse.ArgumentParser(description="Interactive Stage 2 Motor Bench Console")
    parser.add_argument("--port", default="COM10", help="Serial port (default: COM10)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    args = parser.parse_args()

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0.1
    ser.rts = False
    ser.dtr = True
    try:
        ser.open()
    except Exception as exc:
        print(f"Fehler beim Oeffnen von {args.port}: {exc}", file=sys.stderr)
        return 1

    print_help()
    stop_evt = threading.Event()
    t = threading.Thread(target=reader_worker, args=(ser, stop_evt), daemon=True)
    t.start()

    # Always disarm on attach and request initial status report.
    ser.write(b" a")
    ser.flush()

    try:
        while True:
            if not msvcrt.kbhit():
                time.sleep(0.01)
                continue
            ch_bytes = msvcrt.getch()
            if ch_bytes in (b"\x00", b"\xe0"):
                # Discard extended arrow/function key second byte.
                if msvcrt.kbhit():
                    msvcrt.getch()
                continue
            if ch_bytes == b"\x03":  # Ctrl+C
                break
            ch = ch_bytes.decode("latin-1", errors="ignore")
            if ch in ("q", "Q"):
                break
            if ch in ("h", "H", "?"):
                print_help()
                continue
            if ch in (" ", "x", "X", "0"):
                ser.write(b"!STOP\n")
                ser.flush()
                continue
            if ch in ("p", "P"):
                ser.write(b"a")
                ser.flush()
                continue
            if ch == "A":
                ser.write(b"!ARM 1\n")
                ser.flush()
                continue
            if ch == "C":
                ser.write(b"!CAL\n")
                ser.flush()
                continue
            if ch in ("1", "2", "3", "4"):
                ser.write(f"!PULSE {ch}\n".encode("ascii"))
                ser.flush()
                continue
            if ch in ("+", "-", "=", "_", "m", "M", "b", "l", "r"):
                ser.write(ch.encode("ascii"))
                ser.flush()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            ser.write(b"!STOP\n")
            ser.flush()
            time.sleep(0.05)
        except Exception:
            pass
        stop_evt.set()
        t.join(timeout=1.0)
        ser.close()
        print("\n[BENCH] Disarmed & COM10 geschlossen.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
