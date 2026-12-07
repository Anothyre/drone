#!/usr/bin/env python3
"""Minimal HTTP + SSE + Serial bridge for the ESP32-S3 IMU 3D viewer."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import queue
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
        self._latest_payload: str | None = None

        self._serial_lock = threading.Lock()
        self._serial: serial.Serial | None = None
        self._mock_mode = "IMU"

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=32)
        with self._sub_lock:
            self._subscribers.add(q)
            if self._latest_payload is not None:
                q.put_nowait(self._latest_payload)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._sub_lock:
            self._subscribers.discard(q)

    def publish(self, sample: dict[str, Any]) -> None:
        payload = f"data: {json.dumps(sample, separators=(',', ':'))}\n\n"
        with self._sub_lock:
            self._latest_payload = payload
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

    def send_command(self, cmd: str) -> tuple[bool, str]:
        if cmd not in ("i", "n"):
            return False, "invalid command"
        if self.mock:
            self._mock_mode = "NDOF" if cmd == "n" else "IMU"
            return True, self._mock_mode
        with self._serial_lock:
            if self._serial is None or not self._serial.is_open:
                return False, "serial port not open"
            try:
                self._serial.write(cmd.encode("ascii"))
                self._serial.flush()
            except serial.SerialException as exc:
                return False, str(exc)
        return True, cmd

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
        while not self.stop_event.is_set():
            now = time.monotonic()
            t = now - start
            roll = 0.45 * math.sin(t * 1.1)
            pitch = 0.35 * math.sin(t * 0.8 + 0.7)
            yaw = (t * 0.65) % (2.0 * math.pi)
            qw, qx, qy, qz = euler_zyx_to_quat(roll, pitch, yaw)

            gx = math.degrees(0.45 * 1.1 * math.cos(t * 1.1))
            gy = math.degrees(0.35 * 0.8 * math.cos(t * 0.8 + 0.7))
            gz = math.degrees(0.65)

            calib_val = 0xFF if self._mock_mode == "NDOF" else 0xFC
            sample = {
                "t_ms": int(t * 1000),
                "qw": round(qw, 5),
                "qx": round(qx, 5),
                "qy": round(qy, 5),
                "qz": round(qz, 5),
                "gx": round(gx, 2),
                "gy": round(gy, 2),
                "gz": round(gz, 2),
                "mode": self._mock_mode,
                "calib_hex": f"{calib_val:02X}",
                "calib": decode_calib(calib_val),
                "err_0x07": 0,
                "mock": True,
            }
            self.publish(sample)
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
        ser.rts = False
        ser.dtr = False
        ser.open()
        ser.rts = False
        ser.dtr = False
        return ser

    def _run_serial(self) -> None:
        while not self.stop_event.is_set():
            try:
                ser = self._open_serial_no_reset()
                with self._serial_lock:
                    self._serial = ser
                print(f"[serial] connected {self.port} @ {self.baud}", flush=True)
                while not self.stop_event.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="ignore")
                    sample = parse_imu_line(line, is_mock=False)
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
            cmd = payload.get("cmd") if isinstance(payload, dict) else None
            if cmd not in ("i", "n"):
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "cmd must be 'i' or 'n'"})
                return
            ok, detail = hub.send_command(cmd)
            status = HTTPStatus.OK if ok else HTTPStatus.SERVICE_UNAVAILABLE
            self._send_json(status, {"ok": ok, "cmd": cmd, "detail": detail})

    return ImuViewerHandler


def main() -> int:
    parser = argparse.ArgumentParser(description="Live 3D IMU orientation viewer server")
    parser.add_argument("--port", default="COM10", help="Serial port (default: COM10)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate (default: 115200)")
    parser.add_argument("--http-port", type=int, default=8765, help="HTTP server port (default: 8765)")
    parser.add_argument("--mock", action="store_true", help="Run synthetic rotating quaternion demo")
    args = parser.parse_args()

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
    print(f"IMU Viewer ({mode_str}) -> http://127.0.0.1:{args.http_port}/", flush=True)
    try:
        server.serve_forever()
    finally:
        hub.close()
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
