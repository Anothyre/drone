#!/usr/bin/env python3
"""Minimal HTTP + SSE + Serial bridge for the ESP32-S3 V3 Digital Twin."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
import re
import shutil
import signal
import sys
import threading
import time
from typing import Any

import serial

from kicad_v3 import build_v3_stl_bytes, extract_board_v3

VIEWER_DIR = Path(__file__).resolve().parent
INDEX_PATH = VIEWER_DIR / "index.html"
REPO_ROOT = VIEWER_DIR.parents[2]
PCB_V3_PATH = REPO_ROOT / "KiCAD" / "Drone_Flight_Controller" / "Drone_Flight_Controller.kicad_pcb"
STL_FALLBACK_PATH = REPO_ROOT / "CAD" / "Drone_Flight_Controller.stl"
CHUNK_SIZE = 256 * 1024

_BARO_RE = re.compile(
    r"^\[BARO\]\s+valid=(YES|NO)\s+P=([-0-9.]+)\s+hPa\s+T=([-0-9.]+)\s+C\s+rel_alt=([-0-9.]+)\s+m"
)
_POWER_RE = re.compile(
    r"^\[POWER\]\s+valid=(YES|NO)\s+batt=([-0-9.]+)\s+V\s+curr_sense=([-0-9.]+)\s+V\s+source=(\w+)"
)
_GPS_RE = re.compile(
    r"^\[GPS\]\s+detected=(YES|NO)\s+fix=(YES|NO)\s+sats=(\d+).*?lat=([-0-9.]+)\s+lon=([-0-9.]+)\s+alt=([-0-9.]+)\s+m"
)


def decode_calib(calib_val: int) -> dict[str, int]:
    return {
        "sys": (calib_val >> 6) & 0x03,
        "g": (calib_val >> 4) & 0x03,
        "a": (calib_val >> 2) & 0x03,
        "m": calib_val & 0x03,
    }


def parse_imu_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("IMU,"):
        return None
    parts = line.split(",")
    if len(parts) != 12:
        return None
    try:
        t_ms = int(parts[1])
        qw = float(parts[2])
        qx = float(parts[3])
        qy = float(parts[4])
        qz = float(parts[5])
        gx = float(parts[6])
        gy = float(parts[7])
        gz = float(parts[8])
        mode = parts[9].strip() or "IMU"
        calib_val = int(parts[10].strip(), 16) & 0xFF
        err_count = int(parts[11].strip(), 0)
    except ValueError:
        return None

    return {
        "type": "imu",
        "t_ms": t_ms,
        "qw": qw,
        "qx": qx,
        "qy": qy,
        "qz": qz,
        "gx": gx,
        "gy": gy,
        "gz": gz,
        "mode": mode,
        "calib_hex": f"{calib_val:02X}",
        "calib": decode_calib(calib_val),
        "err_0x07": err_count,
        "mock": is_mock,
    }


def parse_env_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("ENV,"):
        return None
    parts = line.split(",")
    if len(parts) != 9:
        return None
    try:
        batt_v = float(parts[4])
        return {
            "type": "env",
            "t_ms": int(parts[1]),
            "pressure_pa": float(parts[2]),
            "temp_c": float(parts[3]),
            "batt_v": batt_v,
            "curr_a": float(parts[5]),
            "on_battery": batt_v > 6.0,
            "led_mask": int(parts[6], 0) & 0x7F,
            "wifi_on": bool(int(parts[7])),
            "armed": bool(int(parts[8])),
            "native": True,
            "mock": is_mock,
        }
    except ValueError:
        return None


def parse_gps_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("GPS,"):
        return None
    parts = line.split(",")
    if len(parts) != 8:
        return None
    try:
        return {
            "type": "gps",
            "t_ms": int(parts[1]),
            "uart_alive": bool(int(parts[2])),
            "fix_type": int(parts[3]),
            "sats": int(parts[4]),
            "lat": float(parts[5]),
            "lon": float(parts[6]),
            "alt_m": float(parts[7]),
            "mock": is_mock,
        }
    except ValueError:
        return None


def parse_mot_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("MOT,"):
        return None
    parts = line.split(",")
    if len(parts) != 6:
        return None
    try:
        return {
            "type": "mot",
            "t_ms": int(parts[1]),
            "motors": [int(parts[2]), int(parts[3]), int(parts[4]), int(parts[5])],
            "mock": is_mock,
        }
    except ValueError:
        return None


def parse_mag_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    line = line.strip()
    if not line.startswith("MAG,"):
        return None
    parts = line.split(",")
    if len(parts) != 5:
        return None
    try:
        t_ms = int(parts[1])
        mx = float(parts[2])
        my = float(parts[3])
        mz = float(parts[4])
    except ValueError:
        return None
    return {
        "type": "mag",
        "t_ms": t_ms,
        "mx": mx,
        "my": my,
        "mz": mz,
        "mag_ut": round(math.sqrt(mx * mx + my * my + mz * mz), 2),
        "mock": is_mock,
    }


def parse_telemetry_line(line: str, is_mock: bool = False) -> dict[str, Any] | None:
    s = line.strip()
    if not s:
        return None
    if s.startswith("IMU,"):
        return parse_imu_line(s, is_mock)
    if s.startswith("ENV,"):
        return parse_env_line(s, is_mock)
    if s.startswith("GPS,"):
        return parse_gps_line(s, is_mock)
    if s.startswith("MOT,"):
        return parse_mot_line(s, is_mock)
    if s.startswith("MAG,"):
        return parse_mag_line(s, is_mock)

    bm = _BARO_RE.match(s)
    if bm and bm.group(1) == "YES":
        return {
            "type": "baro_report",
            "pressure_pa": float(bm.group(2)) * 100.0,
            "temp_c": float(bm.group(3)),
            "alt_m": float(bm.group(4)),
            "mock": is_mock,
        }

    pm = _POWER_RE.match(s)
    if pm and pm.group(1) == "YES":
        return {
            "type": "power_report",
            "batt_v": float(pm.group(2)),
            "curr_sensor_v": float(pm.group(3)),
            "on_battery": pm.group(4) == "BATTERY",
            "mock": is_mock,
        }

    gm = _GPS_RE.match(s)
    if gm:
        return {
            "type": "gps",
            "t_ms": 0,
            "uart_alive": gm.group(1) == "YES",
            "fix_type": 3 if gm.group(2) == "YES" else 0,
            "sats": int(gm.group(3)),
            "lat": float(gm.group(4)),
            "lon": float(gm.group(5)),
            "alt_m": float(gm.group(6)),
            "mock": is_mock,
        }

    if s.startswith("[CMD]"):
        return {"type": "ack", "msg": s, "mock": is_mock}
    return None


def euler_zyx_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qw, qx, qy, qz


class TelemetryHub:
    def __init__(self, mock: bool, port: str, baud: int) -> None:
        self.mock = mock
        self.port = port
        self.baud = baud
        self.stop_event = threading.Event()

        self._sub_lock = threading.Lock()
        self._subscribers: set[queue.Queue[str]] = set()
        self._latest_by_type: dict[str, str] = {}
        self._env_cache: dict[str, Any] = {
            "type": "env",
            "t_ms": 0,
            "pressure_pa": None,
            "temp_c": None,
            "alt_m": 0.0,
            "batt_v": None,
            "curr_a": None,
            "curr_sensor_v": None,
            "on_battery": None,
            "led_mask": 0x01,
            "wifi_on": False,
            "armed": False,
            "native": False,
            "mock": mock,
        }
        self._has_native_env = False

        self._serial_lock = threading.Lock()
        self._serial: serial.Serial | None = None

        self._mock_lock = threading.Lock()
        self._mock_mode = "IMU"
        self._mock_led_mask = 0x01  # Heartbeat LED on
        self._mock_wifi_on = False
        self._mock_seq_until = 0.0
        self._mock_alt_zero = 0.0
        self._mock_last_alt = 0.0
        self._mock_armed = False
        self._mock_motors = [1000, 1000, 1000, 1000]
        self._mot_last_hb = 0.0
        self._serial_armed = False

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=64)
        with self._sub_lock:
            self._subscribers.add(q)
            for payload in self._latest_by_type.values():
                try:
                    q.put_nowait(payload)
                except queue.Full:
                    break
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._sub_lock:
            self._subscribers.discard(q)

    def publish(self, sample: dict[str, Any]) -> None:
        msg_type = str(sample.get("type", "imu"))
        if msg_type in ("baro_report", "power_report"):
            with self._sub_lock:
                if msg_type == "baro_report":
                    self._env_cache["pressure_pa"] = sample["pressure_pa"]
                    self._env_cache["temp_c"] = sample["temp_c"]
                    self._env_cache["alt_m"] = sample["alt_m"]
                else:
                    self._env_cache["batt_v"] = sample["batt_v"]
                    self._env_cache["curr_sensor_v"] = sample["curr_sensor_v"]
                    self._env_cache["on_battery"] = sample["on_battery"]
                self._env_cache["native"] = False
                self._env_cache["mock"] = sample.get("mock", False)
                merged = dict(self._env_cache)
            self.publish(merged)
            return

        if msg_type == "env":
            with self._sub_lock:
                if sample.get("native"):
                    self._has_native_env = True
                self._env_cache.update(sample)

        payload = f"data: {json.dumps(sample, separators=(',', ':'))}\n\n"
        with self._sub_lock:
            if msg_type in ("imu", "env", "gps", "mot", "mag"):
                self._latest_by_type[msg_type] = payload
            for q in tuple(self._subscribers):
                if q.full():
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        pass
                try:
                    q.put_nowait(payload)
                except queue.Full:
                    pass

    def _format_wire_cmd(self, payload: dict[str, Any]) -> tuple[str | None, str]:
        cmd = str(payload.get("cmd", "")).strip()
        if cmd in ("i", "n", "z", "b", "l", "a", "r", "s"):
            return cmd, cmd
        if cmd == "!BEEP":
            return "b", "buzzer=OK"
        if cmd == "!LEDSEQ":
            return "l", "led_sweep=OK"
        if cmd == "!LED":
            idx = payload.get("idx")
            val = 1 if payload.get("val") else 0
            if idx == "ALL":
                return f"!LED ALL {val}\n", f"led ALL={val}"
            if isinstance(idx, int) and 0 <= idx <= 6:
                return f"!LED {idx} {val}\n", f"led {idx}={val}"
            return None, "invalid LED index"
        if cmd == "!WIFI":
            val = 1 if payload.get("val") else 0
            return f"!WIFI {val}\n", f"wifi={'ON' if val else 'OFF'}"
        if cmd == "!ARM":
            val = 1 if payload.get("val") else 0
            return f"!ARM {val}\n", f"armed={val}"
        if cmd == "!MOT":
            ch = payload.get("ch")
            try:
                us = int(payload.get("us", 1000))
            except (TypeError, ValueError):
                return None, "invalid motor us"
            us = max(1000, min(1250, us))
            if ch == "ALL":
                return f"!MOT ALL {us}\n", f"mot ALL={us}"
            if isinstance(ch, int) and 1 <= ch <= 4:
                return f"!MOT {ch} {us}\n", f"mot {ch}={us}"
            return None, "invalid motor channel"
        if cmd == "!STOP":
            return "!STOP\n", "stop"
        return None, "unsupported command"

    def send_command(self, payload: dict[str, Any]) -> tuple[bool, str]:
        wire, desc = self._format_wire_cmd(payload)
        if wire is None:
            return False, desc

        cmd = str(payload.get("cmd", "")).strip()
        if self.mock:
            with self._mock_lock:
                if cmd == "i":
                    self._mock_mode = "IMU"
                    return True, "IMU"
                if cmd == "n":
                    self._mock_mode = "NDOF"
                    return True, "NDOF"
                if cmd == "z":
                    self._mock_alt_zero = self._mock_last_alt
                    self.publish({"type": "ack", "msg": "[CMD] baro_tare=0.00 m", "mock": True})
                    return True, "baro_tare=0.00 m"
                if cmd in ("b", "!BEEP"):
                    self.publish({"type": "ack", "msg": "[CMD] buzzer=OK", "mock": True})
                    return True, "buzzer=OK"
                if cmd in ("l", "!LEDSEQ"):
                    self._mock_seq_until = time.monotonic() + 2.1
                    self.publish({"type": "ack", "msg": "[CMD] led_sweep=OK", "mock": True})
                    return True, "led_sweep=OK"
                if cmd == "a":
                    self.publish({"type": "ack", "msg": "[CMD] report=OK", "mock": True})
                    return True, "report=OK"
                if cmd in ("r", "s"):
                    self.publish({"type": "ack", "msg": f"[CMD] {cmd}=OK", "mock": True})
                    return True, f"{cmd}=OK"
                if cmd == "!LED":
                    idx = payload.get("idx")
                    val = 1 if payload.get("val") else 0
                    if idx == "ALL":
                        self._mock_led_mask = 0x7F if val else 0x00
                    else:
                        bit = 1 << int(idx)
                        self._mock_led_mask = (self._mock_led_mask | bit) if val else (self._mock_led_mask & ~bit)
                    self.publish({"type": "ack", "msg": f"[CMD] {desc}", "mock": True})
                    return True, desc
                if cmd == "!WIFI":
                    self._mock_wifi_on = bool(payload.get("val"))
                    ip_txt = " ip=192.168.4.1" if self._mock_wifi_on else ""
                    self.publish({"type": "ack", "msg": f"[CMD] wifi={'ON' if self._mock_wifi_on else 'OFF'}{ip_txt}", "mock": True})
                    return True, "ON" if self._mock_wifi_on else "OFF"
                if cmd == "!ARM":
                    arm = bool(payload.get("val"))
                    self._mock_armed = arm
                    if not arm:
                        self._mock_motors = [1000, 1000, 1000, 1000]
                    self._mot_last_hb = time.monotonic()
                    self.publish({"type": "ack", "msg": f"[CMD] armed={1 if arm else 0}", "mock": True})
                    return True, "armed=1" if arm else "armed=0"
                if cmd == "!MOT":
                    if not self._mock_armed:
                        return False, "disarmed"
                    ch = payload.get("ch")
                    us = max(1000, min(1250, int(payload.get("us", 1000))))
                    if ch == "ALL":
                        self._mock_motors = [us, us, us, us]
                    else:
                        self._mock_motors[int(ch) - 1] = us
                    self._mot_last_hb = time.monotonic()
                    self.publish({"type": "ack", "msg": f"[CMD] {desc}", "mock": True})
                    return True, desc
                if cmd == "!STOP":
                    self._mock_armed = False
                    self._mock_motors = [1000, 1000, 1000, 1000]
                    self.publish({"type": "ack", "msg": "[CMD] STOP", "mock": True})
                    return True, "STOP"
            return True, desc

        with self._serial_lock:
            if self._serial is None or not self._serial.is_open:
                return False, "serial port not open"
            try:
                self._serial.write(wire.encode("ascii"))
                self._serial.flush()
            except serial.SerialException as exc:
                return False, str(exc)
            if cmd == "!ARM":
                self._serial_armed = bool(payload.get("val"))
                self._mot_last_hb = time.monotonic()
            elif cmd == "!MOT":
                self._mot_last_hb = time.monotonic()
            elif cmd == "!STOP":
                self._serial_armed = False
        return True, desc

    def close(self) -> None:
        self.stop_event.set()
        with self._serial_lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except serial.SerialException:
                    pass
                self._serial = None

    def run_source(self) -> None:
        if self.mock:
            self._run_mock()
        else:
            self._run_serial()

    def _run_mock(self) -> None:
        start = time.monotonic()
        next_tick = start
        period = 0.02  # 50 Hz
        tick = 0
        while not self.stop_event.is_set():
            now = time.monotonic()
            t = now - start
            t_ms = int(t * 1000)

            watchdog_triggered = False
            with self._mock_lock:
                mode = self._mock_mode
                wifi_on = self._mock_wifi_on
                alt_zero = self._mock_alt_zero
                if self._mock_armed and any(m > 1000 for m in self._mock_motors) and (now - self._mot_last_hb > 1.5):
                    self._mock_motors = [1000, 1000, 1000, 1000]
                    self._mock_armed = False
                    watchdog_triggered = True
                armed = self._mock_armed
                motors = list(self._mock_motors)
                if now < self._mock_seq_until:
                    step = int((t * 10) % 7)
                    led_mask = 1 << step
                else:
                    led_mask = self._mock_led_mask
            if watchdog_triggered:
                self.publish({"type": "ack", "msg": "[CMD] watchdog=STOP", "mock": True})

            roll = 0.36 * math.sin(t * 0.95)
            pitch = 0.28 * math.sin(t * 0.72 + 0.6)
            yaw = (t * 0.42) % (2.0 * math.pi)
            qw, qx, qy, qz = euler_zyx_to_quat(roll, pitch, yaw)

            gx = math.degrees(0.36 * 0.95 * math.cos(t * 0.95))
            gy = math.degrees(0.28 * 0.72 * math.cos(t * 0.72 + 0.6))
            gz = math.degrees(0.42)

            calib_val = 0xFF if mode == "NDOF" else 0xFC
            self.publish({
                "type": "imu",
                "t_ms": t_ms,
                "qw": round(qw, 5),
                "qx": round(qx, 5),
                "qy": round(qy, 5),
                "qz": round(qz, 5),
                "gx": round(gx, 2),
                "gy": round(gy, 2),
                "gz": round(gz, 2),
                "mode": mode,
                "calib_hex": f"{calib_val:02X}",
                "calib": decode_calib(calib_val),
                "err_0x07": 0,
                "mock": True,
            })

            if tick % 5 == 0:
                raw_alt = 0.24 * (1.0 - math.cos(t * 0.45))
                with self._mock_lock:
                    self._mock_last_alt = raw_alt
                rel_alt = raw_alt - alt_zero
                pressure_pa = 101325.0 - raw_alt * 11.95
                temp_c = 24.4 + 0.12 * math.sin(t * 0.15)
                batt_v = 15.42 - 0.02 * math.sin(t * 0.2)
                mot_load = sum(max(0, m - 1000) / 250.0 * 0.8 for m in motors) if armed else 0.0
                curr_a = (0.46 if wifi_on else 0.34) + 0.015 * bin(led_mask).count("1") + mot_load
                self.publish({
                    "type": "env",
                    "t_ms": t_ms,
                    "pressure_pa": round(pressure_pa, 2),
                    "temp_c": round(temp_c, 2),
                    "alt_m": round(rel_alt, 3),
                    "batt_v": round(batt_v, 2),
                    "curr_a": round(curr_a, 2),
                    "curr_sensor_v": round(curr_a * 0.1, 3),
                    "on_battery": True,
                    "led_mask": led_mask,
                    "wifi_on": wifi_on,
                    "armed": armed,
                    "native": True,
                    "mock": True,
                })
                self.publish({
                    "type": "mot",
                    "t_ms": t_ms,
                    "motors": motors,
                    "armed": armed,
                    "mock": True,
                })
                if mode == "NDOF":
                    emi = mot_load * 3.1
                    mx = 21.4 + 0.8 * math.sin(t * 0.7) + emi
                    my = 3.2 + 0.6 * math.cos(t * 0.5) - 0.5 * emi
                    mz = -42.8 + 0.4 * math.sin(t * 0.3) + 0.8 * emi
                else:
                    mx = my = mz = 0.0
                self.publish({
                    "type": "mag",
                    "t_ms": t_ms,
                    "mx": round(mx, 2),
                    "my": round(my, 2),
                    "mz": round(mz, 2),
                    "mag_ut": round(math.sqrt(mx * mx + my * my + mz * mz), 2),
                    "mock": True,
                })

            if tick % 25 == 0:
                self.publish({
                    "type": "gps",
                    "t_ms": t_ms,
                    "uart_alive": True,
                    "fix_type": 3,
                    "sats": 8,
                    "lat": 48.0427,
                    "lon": 14.4213,
                    "alt_m": 310.4,
                    "mock": True,
                })

            tick += 1
            next_tick += period
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0:
                self.stop_event.wait(sleep_s)
            else:
                next_tick = time.monotonic()

    def _open_serial_no_reset(self) -> serial.Serial:
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baud
        ser.timeout = 0.25
        ser.rtscts = False
        ser.dsrdtr = False
        if sys.platform == "win32":
            ser.rts = False
            ser.dtr = False
            ser.open()
            ser.rts = False
            ser.dtr = False
        else:
            # Avoid toggling DTR/RTS into the ESP32-S3 USB-Serial/JTAG reset state on POSIX.
            ser.open()
            import termios
            fd = ser.fileno()
            attrs = termios.tcgetattr(fd)
            attrs[2] &= ~termios.HUPCL
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return ser

    def _run_serial(self) -> None:
        while not self.stop_event.is_set():
            try:
                ser = self._open_serial_no_reset()
                with self._serial_lock:
                    self._serial = ser
                print(f"[serial] connected {self.port} @ {self.baud}", flush=True)
                # Request initial Baro/Power/GPS report once without blocking startup
                if not self.stop_event.wait(0.3):
                    with self._serial_lock:
                        if self._serial is not None and self._serial.is_open:
                            self._serial.write(b"a")
                            self._serial.flush()
                last_poll = time.monotonic()
                while not self.stop_event.is_set():
                    # Poll the sensor report (Baro/Power/GPS) at 2 Hz until firmware streams native ENV lines
                    if not self._has_native_env and (time.monotonic() - last_poll >= 0.5):
                        last_poll = time.monotonic()
                        with self._serial_lock:
                            if self._serial is not None and self._serial.is_open:
                                self._serial.write(b"a")
                    with self._serial_lock:
                        if self._serial_armed and (time.monotonic() - self._mot_last_hb > 1.5):
                            if self._serial is not None and self._serial.is_open:
                                self._serial.write(b"!STOP\n")
                                self._serial.flush()
                            self._serial_armed = False
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="ignore")
                    sample = parse_telemetry_line(line, is_mock=False)
                    if sample is not None:
                        self.publish(sample)
            except serial.SerialException as exc:
                print(f"[serial] {exc}", file=sys.stderr, flush=True)
                with self._serial_lock:
                    if self._serial is not None:
                        try:
                            self._serial.close()
                        except serial.SerialException:
                            pass
                        self._serial = None
                self.stop_event.wait(1.0)


def make_handler(hub: TelemetryHub, board_json_bytes: bytes | None, board_stl_bytes: bytes | None) -> type[BaseHTTPRequestHandler]:
    class ImuViewerHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_bytes(self, body: bytes, content_type: str, cache_control: str) -> None:
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", cache_control)
            self.end_headers()
            self.wfile.write(body)

        def _send_json(self, status: int, data: dict[str, Any]) -> None:
            body = json.dumps(data, separators=(",", ":")).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _serve_file(self, path: Path, content_type: str, cache_control: str) -> None:
            if not path.is_file():
                self.send_error(HTTPStatus.NOT_FOUND, f"Missing {path.name}")
                return
            size = path.stat().st_size
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(size))
            self.send_header("Cache-Control", cache_control)
            self.end_headers()
            with path.open("rb") as f:
                shutil.copyfileobj(f, self.wfile, length=CHUNK_SIZE)

        def do_GET(self) -> None:
            route = self.path.split("?", 1)[0]
            try:
                if route == "/":
                    self._serve_file(INDEX_PATH, "text/html; charset=utf-8", "no-store")
                elif route == "/board_v3.json":
                    if board_json_bytes is None:
                        self.send_error(HTTPStatus.NOT_FOUND, "Missing V3 KiCad PCB")
                    else:
                        self._send_bytes(board_json_bytes, "application/json; charset=utf-8", "public, max-age=3600")
                elif route == "/board.stl":
                    if board_stl_bytes is not None:
                        self._send_bytes(board_stl_bytes, "application/octet-stream", "public, max-age=3600")
                    else:
                        self._serve_file(STL_FALLBACK_PATH, "application/octet-stream", "public, max-age=3600")
                elif route.startswith("/vendor/"):
                    vendor_root = (INDEX_PATH.parent / "vendor").resolve()
                    rel = route[len("/vendor/"):]
                    target = (vendor_root / rel).resolve()
                    if vendor_root in target.parents and target.is_file():
                        self._serve_file(target, "text/javascript; charset=utf-8", "public, max-age=86400")
                    else:
                        self.send_error(HTTPStatus.NOT_FOUND)
                elif route == "/events":
                    self._serve_sse()
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _serve_sse(self) -> None:
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()

            sub_q = hub.subscribe()
            try:
                while not hub.stop_event.is_set():
                    try:
                        chunk = sub_q.get(timeout=2.0)
                    except queue.Empty:
                        chunk = ": keepalive\n\n"
                    self.wfile.write(chunk.encode("utf-8"))
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass
            finally:
                hub.unsubscribe(sub_q)

        def do_POST(self) -> None:
            route = self.path.split("?", 1)[0]
            if route != "/cmd":
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "invalid Content-Length"})
                return
            if length <= 0 or length > 1024:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "invalid body size"})
                return
            raw = self.rfile.read(length)
            try:
                payload = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "invalid JSON"})
                return
            if not isinstance(payload, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "expected JSON object"})
                return
            ok, detail = hub.send_command(payload)
            status = HTTPStatus.OK if ok else (HTTPStatus.SERVICE_UNAVAILABLE if "serial" in detail else HTTPStatus.BAD_REQUEST)
            self._send_json(status, {"ok": ok, "cmd": payload.get("cmd"), "detail": detail})

    return ImuViewerHandler


def normalize_serial_port(port: str) -> str:
    p = port.strip()
    if p.isdigit():
        return f"COM{p}"
    if p.lower().startswith("com") and p[3:].isdigit():
        return f"COM{p[3:]}"
    return p


def main() -> int:
    parser = argparse.ArgumentParser(description="Live 3D V3 Flight Controller Digital Twin server")
    parser.add_argument("--port", default="COM10", help="Serial port (default: COM10)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--http-port", type=int, default=8765, help="HTTP server port (default: 8765)")
    parser.add_argument("--mock", action="store_true", help="Run full synthetic V3 hardware demo")
    args = parser.parse_args()
    args.port = normalize_serial_port(args.port)

    if not INDEX_PATH.is_file():
        print(f"Missing {INDEX_PATH}", file=sys.stderr)
        return 1

    board_json_bytes: bytes | None = None
    board_stl_bytes: bytes | None = None
    if PCB_V3_PATH.is_file():
        v3_data = extract_board_v3(PCB_V3_PATH)
        board_json_bytes = json.dumps(v3_data, separators=(",", ":")).encode("utf-8")
        board_stl_bytes = build_v3_stl_bytes(v3_data)
    elif not STL_FALLBACK_PATH.is_file():
        print(f"Missing PCB ({PCB_V3_PATH}) and fallback STL ({STL_FALLBACK_PATH})", file=sys.stderr)
        return 1

    hub = TelemetryHub(mock=args.mock, port=args.port, baud=args.baud)
    source_thread = threading.Thread(target=hub.run_source, daemon=True)
    source_thread.start()

    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_handler(hub, board_json_bytes, board_stl_bytes))
    server.daemon_threads = True

    def handle_sig(_signum: int, _frame: Any) -> None:
        hub.close()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_sig)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, handle_sig)

    mode_str = "MOCK" if args.mock else f"SERIAL {args.port}@{args.baud}"
    print(f"V3 Digital Twin ({mode_str}) -> http://127.0.0.1:{args.http_port}/", flush=True)
    try:
        server.serve_forever()
    finally:
        hub.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
