"""ESP32-S3 quadcopter ground station cockpit: 50 Hz UDP control uplink (14550),
50 Hz binary UDP telemetry HUD (14551), and automatic laptop CSV flight logger.

Run with:
    py -3.12 groundstation/boden.py
    py -3.12 groundstation/boden.py --host 127.0.0.1 --mode direct --cap 0.70
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime
import math
from pathlib import Path
import socket
import struct
import time
from typing import Optional, TextIO

import pygame

# =========================
# Wire Protocol Constants (see docs/PROTOCOL.md)
# =========================
MAGIC = 0x44524F4E  # "DRON"
DEFAULT_HOST = "192.168.4.1"
DEFAULT_PORT = 14550
PACKET_SIZE = 29

TELEM_MAGIC = 0x54454C4D  # "TELM"
DEFAULT_TELEM_PORT = 14551
TELEM_STRUCT = struct.Struct("<I H I 4f 3f 3f 4f 4H B B H H")
TELEM_PACKET_SIZE = TELEM_STRUCT.size
assert TELEM_PACKET_SIZE == 80, f"Expected 80-byte telemetry struct, got {TELEM_PACKET_SIZE}"
TELEM_TIMEOUT_S = 0.50

SEND_HZ = 50
EVENT_REPEAT_FRAMES = 5  # 100 ms @ 50 Hz

# =========================
# Control & Safety Constants
# =========================
STICK_DEADZONE = 0.10
TRIGGER_DEADZONE = 0.03
DEFAULT_THROTTLE_CAP = 0.70  # Safe default for 4S + 9450 props
CAP_STEP = 0.05
CAP_MIN_UI = 0.15
CAP_MAX_UI = 0.85
CAP_MIN_CLI = 0.10
CAP_MAX_CLI = 1.00
Z_RATE_PER_SEC = 0.55
KBD_RAMP_UP = 4.5      # Units/s when holding a key
KBD_RAMP_RETURN = 6.5  # Units/s when releasing a key
ARM_HOLD_S = 1.0
ARM_ZERO_Z_TOL = 0.02
ARM_ZERO_RT_TOL = 0.05
TOAST_DURATION_S = 2.8

# Event IDs (wire field 'mode')
EVENT_NONE = 0
EVENT_INIT_COMPLETE = 1
EVENT_TESTS_PASS = 2
EVENT_ERROR = 3
EVENT_ARM_CMD = 4
EVENT_TAKEOFF_CMD = 5
EVENT_TOUCHDOWN = 6
EVENT_TARGET_ALT_REACHED = 7
EVENT_STABILIZE_CMD = 8
EVENT_ALT_HOLD_CMD = 9
EVENT_POS_HOLD_CMD = 10
EVENT_MISSION_CMD = 11
EVENT_ABORT_CMD = 12
EVENT_MISSION_COMPLETE = 13
EVENT_LAND_CMD = 14
EVENT_EXCEPTION = 15

EVENT_NAMES = {
    EVENT_NONE: "NONE",
    EVENT_INIT_COMPLETE: "INIT_OK",
    EVENT_TESTS_PASS: "TESTS_PASS",
    EVENT_ERROR: "ERROR",
    EVENT_ARM_CMD: "ARM",
    EVENT_TAKEOFF_CMD: "TAKEOFF",
    EVENT_TOUCHDOWN: "TOUCHDOWN",
    EVENT_TARGET_ALT_REACHED: "ALT_REACHED",
    EVENT_STABILIZE_CMD: "STABILIZE",
    EVENT_ALT_HOLD_CMD: "ALT_HOLD",
    EVENT_POS_HOLD_CMD: "POS_HOLD",
    EVENT_MISSION_CMD: "MISSION",
    EVENT_ABORT_CMD: "ABORT",
    EVENT_MISSION_COMPLETE: "MISSION_DONE",
    EVENT_LAND_CMD: "LAND",
    EVENT_EXCEPTION: "EXCEPTION",
}

STATE_NAMES = {
    0: "DISARMED",
    1: "ARMED",
    2: "CALIBRATING",
    3: "FAILSAFE",
}

FLAG_DEFS = (
    (0, "IMU"),
    (1, "BARO"),
    (2, "RC"),
    (3, "BATT"),
    (4, "GPS"),
    (5, "WIFI"),
    (6, "NDOF"),
)

CSV_COLUMNS = (
    "host_ts_s",
    "telem_seq",
    "telem_ts_ms",
    "state",
    "flags",
    "rc_rx_pps",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "qw",
    "qx",
    "qy",
    "qz",
    "gx_dps",
    "gy_dps",
    "gz_dps",
    "baro_alt_m",
    "baro_temp_c",
    "batt_v",
    "curr_a",
    "m1_us",
    "m2_us",
    "m3_us",
    "m4_us",
    "cmd_roll",
    "cmd_pitch",
    "cmd_z",
    "cmd_yaw",
    "cmd_mode",
)

# UI Palette
WIN_W = 1180
WIN_H = 720
BG_COLOR = (17, 21, 28)        # #11151C
CARD_COLOR = (26, 32, 44)      # #1A202C
BORDER_COLOR = (43, 52, 69)    # #2B3445
WELL_COLOR = (15, 19, 26)
TEXT_MAIN = (232, 238, 247)
TEXT_MUTED = (142, 155, 176)
COLOR_GREEN = (34, 197, 94)
COLOR_GREEN_DIM = (22, 101, 52)
COLOR_RED = (239, 68, 68)
COLOR_RED_BRIGHT = (255, 72, 72)
COLOR_AMBER = (245, 158, 11)
COLOR_CYAN = (34, 211, 238)
COLOR_GRAY = (100, 116, 139)
COLOR_GHOST = (71, 85, 105)
COLOR_DOT = (56, 189, 248)
SKY_COLOR = (37, 99, 168)
GROUND_COLOR = (120, 74, 42)


@dataclass
class GamepadState:
    connected: bool = False
    name: str = ""
    left_x: float = 0.0    # Yaw
    left_y: float = 0.0    # Climb / Z-rate (+up)
    right_x: float = 0.0   # Roll
    right_y: float = 0.0   # Pitch (+up/forward)
    lt: float = 0.0        # Left trigger [0..1]
    rt: float = 0.0        # Right trigger [0..1]
    btn_a: bool = False
    btn_b: bool = False
    btn_x: bool = False
    btn_y: bool = False
    btn_lb: bool = False
    btn_rb: bool = False
    btn_back: bool = False
    hat_y: int = 0         # +1 up, -1 down


@dataclass
class TelemetryPacket:
    seq: int
    timestamp_ms: int
    qw: float
    qx: float
    qy: float
    qz: float
    gx_dps: float
    gy_dps: float
    gz_dps: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    baro_alt_m: float
    baro_temp_c: float
    batt_v: float
    curr_a: float
    m1_us: int
    m2_us: int
    m3_us: int
    m4_us: int
    state: int
    flags: int
    rc_rx_pps: int


class CsvFlightLogger:
    """Automatic CSV flight recorder replacing the faulty V3 MicroSD slot."""

    def __init__(self, log_dir: Path, enabled: bool = True) -> None:
        self.log_dir = Path(log_dir)
        self.enabled = enabled
        self._file: Optional[TextIO] = None
        self._writer: Optional[csv.writer] = None
        self.filepath: Optional[Path] = None
        self.row_count = 0
        self._last_flush = 0.0

    @property
    def is_recording(self) -> bool:
        return self._file is not None

    def start(self) -> Path:
        if self._file is not None and self.filepath is not None:
            return self.filepath
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        path = self.log_dir / f"flight_{stamp}.csv"
        idx = 1
        while path.exists():
            path = self.log_dir / f"flight_{stamp}_{idx}.csv"
            idx += 1
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(CSV_COLUMNS)
        self._file.flush()
        self.filepath = path
        self.row_count = 0
        self._last_flush = time.monotonic()
        return path

    def log(
        self,
        host_ts_s: float,
        telem: TelemetryPacket,
        cmd_roll: float,
        cmd_pitch: float,
        cmd_z: float,
        cmd_yaw: float,
        cmd_mode: int,
    ) -> None:
        if not self.enabled:
            return
        if self._writer is None:
            self.start()
        assert self._writer is not None and self._file is not None
        self._writer.writerow((
            f"{host_ts_s:.4f}",
            telem.seq,
            telem.timestamp_ms,
            telem.state,
            telem.flags,
            telem.rc_rx_pps,
            f"{telem.roll_deg:.3f}",
            f"{telem.pitch_deg:.3f}",
            f"{telem.yaw_deg:.3f}",
            f"{telem.qw:.5f}",
            f"{telem.qx:.5f}",
            f"{telem.qy:.5f}",
            f"{telem.qz:.5f}",
            f"{telem.gx_dps:.3f}",
            f"{telem.gy_dps:.3f}",
            f"{telem.gz_dps:.3f}",
            f"{telem.baro_alt_m:.3f}",
            f"{telem.baro_temp_c:.2f}",
            f"{telem.batt_v:.3f}",
            f"{telem.curr_a:.3f}",
            telem.m1_us,
            telem.m2_us,
            telem.m3_us,
            telem.m4_us,
            f"{cmd_roll:.4f}",
            f"{cmd_pitch:.4f}",
            f"{cmd_z:.4f}",
            f"{cmd_yaw:.4f}",
            cmd_mode,
        ))
        self.row_count += 1
        now = time.monotonic()
        if now - self._last_flush >= 1.0:
            self._file.flush()
            self._last_flush = now

    def stop(self) -> None:
        if self._file is not None:
            try:
                self._file.flush()
                self._file.close()
            except Exception:
                pass
            self._file = None
            self._writer = None


def clamp(value: float, minimum: float, maximum: float) -> float:
    return max(minimum, min(maximum, value))


def ramp_axis(current: float, target: float, dt: float) -> float:
    rate = KBD_RAMP_UP if abs(target) > abs(current) else KBD_RAMP_RETURN
    step = rate * dt
    if current < target:
        return min(target, current + step)
    if current > target:
        return max(target, current - step)
    return target


def apply_deadzone(value: float, deadzone: float) -> float:
    if abs(value) < deadzone:
        return 0.0
    sign = 1.0 if value >= 0.0 else -1.0
    scaled = (abs(value) - deadzone) / (1.0 - deadzone)
    return sign * clamp(scaled, 0.0, 1.0)


def normalize_trigger(raw_axis: float, deadzone: float = TRIGGER_DEADZONE) -> float:
    value = clamp((raw_axis + 1.0) * 0.5, 0.0, 1.0)
    if value < deadzone:
        return 0.0
    return clamp((value - deadzone) / (1.0 - deadzone), 0.0, 1.0)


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


def build_control_packet(
    seq: int,
    x: float,
    y: float,
    z: float,
    yaw: float,
    mode: int,
    timestamp_ms: Optional[int] = None,
) -> bytes:
    """Pack a 29-byte little-endian control packet with CRC-16-IBM over zeroed CRC field."""
    if timestamp_ms is None:
        timestamp_ms = int(time.time() * 1000) & 0xFFFFFFFF
    else:
        timestamp_ms &= 0xFFFFFFFF

    packet_without_crc = struct.pack(
        "<I H I f f f f B",
        MAGIC,
        seq & 0xFFFF,
        timestamp_ms,
        float(clamp(x, -1.0, 1.0)),
        float(clamp(y, -1.0, 1.0)),
        float(clamp(z, 0.0, 1.0)),
        float(clamp(yaw, -1.0, 1.0)),
        mode & 0xFF,
    )
    crc = crc16_ibm(packet_without_crc + b"\x00\x00")
    return packet_without_crc + struct.pack("<H", crc)


def parse_telemetry_packet(data: bytes) -> Optional[TelemetryPacket]:
    """Validate and unpack an 80-byte binary TELM packet (UDP 14551)."""
    if len(data) != TELEM_PACKET_SIZE:
        return None
    fields = TELEM_STRUCT.unpack(data)
    magic = fields[0]
    if magic != TELEM_MAGIC:
        return None
    rx_crc = fields[-1]
    expected_crc = crc16_ibm(data[:78] + b"\x00\x00")
    if rx_crc != expected_crc:
        return None
    # Verify all 14 float fields are finite
    for val in fields[3:17]:
        if not math.isfinite(val):
            return None
    return TelemetryPacket(
        seq=fields[1],
        timestamp_ms=fields[2],
        qw=fields[3],
        qx=fields[4],
        qy=fields[5],
        qz=fields[6],
        gx_dps=fields[7],
        gy_dps=fields[8],
        gz_dps=fields[9],
        roll_deg=fields[10],
        pitch_deg=fields[11],
        yaw_deg=fields[12],
        baro_alt_m=fields[13],
        baro_temp_c=fields[14],
        batt_v=fields[15],
        curr_a=fields[16],
        m1_us=fields[17],
        m2_us=fields[18],
        m3_us=fields[19],
        m4_us=fields[20],
        state=fields[21],
        flags=fields[22],
        rc_rx_pps=fields[23],
    )


def init_joystick(
    joystick: Optional["pygame.joystick.Joystick"],
) -> Optional["pygame.joystick.Joystick"]:
    if joystick is not None:
        try:
            if joystick.get_init() and pygame.joystick.get_count() > 0:
                return joystick
        except Exception:
            pass
        try:
            joystick.quit()
        except Exception:
            pass

    if pygame.joystick.get_count() <= 0:
        return None

    try:
        new_joystick = pygame.joystick.Joystick(0)
        new_joystick.init()
        print(f"\nGamepad connected: {new_joystick.get_name()}")
        return new_joystick
    except Exception:
        return None


def read_gamepad(joystick: Optional["pygame.joystick.Joystick"]) -> GamepadState:
    state = GamepadState()
    if joystick is None or pygame.joystick.get_count() <= 0:
        return state
    try:
        if not joystick.get_init():
            return state
        state.connected = True
        state.name = joystick.get_name()
        num_axes = joystick.get_numaxes()
        num_buttons = joystick.get_numbuttons()
        num_hats = joystick.get_numhats()

        # Mode 2 stick layout verified on Xbox Series X Controller (SDL 2.28.4 / pygame 2.6.1):
        # Axis 0: Left X  (Yaw), Axis 1: Left Y (Climb / Z-rate, inverted so up = +1.0)
        # Axis 2: Right X (Roll), Axis 3: Right Y (Pitch, inverted so up = +1.0)
        # Axis 4: LT (-1..+1), Axis 5: RT (-1..+1)
        if num_axes >= 6:
            state.left_x = apply_deadzone(joystick.get_axis(0), STICK_DEADZONE)
            state.left_y = apply_deadzone(-joystick.get_axis(1), STICK_DEADZONE)
            state.right_x = apply_deadzone(joystick.get_axis(2), STICK_DEADZONE)
            state.right_y = apply_deadzone(-joystick.get_axis(3), STICK_DEADZONE)
            state.lt = normalize_trigger(joystick.get_axis(4))
            state.rt = normalize_trigger(joystick.get_axis(5))
        elif num_axes == 5:
            state.left_x = apply_deadzone(joystick.get_axis(0), STICK_DEADZONE)
            state.left_y = apply_deadzone(-joystick.get_axis(1), STICK_DEADZONE)
            combined = clamp(joystick.get_axis(2), -1.0, 1.0)
            state.lt = apply_deadzone(max(0.0, combined), TRIGGER_DEADZONE)
            state.rt = apply_deadzone(max(0.0, -combined), TRIGGER_DEADZONE)
            state.right_x = apply_deadzone(joystick.get_axis(3), STICK_DEADZONE)
            state.right_y = apply_deadzone(-joystick.get_axis(4), STICK_DEADZONE)
        elif num_axes >= 4:
            state.left_x = apply_deadzone(joystick.get_axis(0), STICK_DEADZONE)
            state.left_y = apply_deadzone(-joystick.get_axis(1), STICK_DEADZONE)
            state.right_x = apply_deadzone(joystick.get_axis(2), STICK_DEADZONE)
            state.right_y = apply_deadzone(-joystick.get_axis(3), STICK_DEADZONE)
            if num_buttons > 6:
                state.lt = 1.0 if joystick.get_button(6) else 0.0
            if num_buttons > 7:
                state.rt = 1.0 if joystick.get_button(7) else 0.0
        elif num_axes >= 2:
            state.left_x = apply_deadzone(joystick.get_axis(0), STICK_DEADZONE)
            state.left_y = apply_deadzone(-joystick.get_axis(1), STICK_DEADZONE)

        if num_buttons > 0:
            state.btn_a = bool(joystick.get_button(0))
        if num_buttons > 1:
            state.btn_b = bool(joystick.get_button(1))
        if num_buttons > 2:
            state.btn_x = bool(joystick.get_button(2))
        if num_buttons > 3:
            state.btn_y = bool(joystick.get_button(3))
        if num_buttons > 4:
            state.btn_lb = bool(joystick.get_button(4))
        if num_buttons > 5:
            state.btn_rb = bool(joystick.get_button(5))
        if num_buttons > 6:
            state.btn_back = bool(joystick.get_button(6))

        if num_hats > 0:
            _, hat_y = joystick.get_hat(0)
            state.hat_y = int(hat_y)
    except Exception:
        return GamepadState()

    return state


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="ESP32-S3 drone ground station cockpit (UDP 14550/14551)")
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"Target IP (default: {DEFAULT_HOST})")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"Uplink UDP port (default: {DEFAULT_PORT})")
    parser.add_argument(
        "--telem-port",
        type=int,
        default=DEFAULT_TELEM_PORT,
        help=f"Downlink telemetry UDP port (default: {DEFAULT_TELEM_PORT})",
    )
    parser.add_argument(
        "--cap",
        type=float,
        default=DEFAULT_THROTTLE_CAP,
        help=f"Initial software throttle cap {CAP_MIN_CLI:.2f}..{CAP_MAX_CLI:.2f} (default: {DEFAULT_THROTTLE_CAP:.2f})",
    )
    parser.add_argument(
        "--mode",
        choices=("direct", "hold"),
        default="direct",
        help="Initial throttle mode: 'direct' (RT trigger) or 'hold' (integrator)",
    )
    parser.add_argument("--no-log", action="store_true", help="Disable automatic CSV telemetry logging")
    return parser.parse_args()


def _draw_pill(
    surface: pygame.Surface,
    font: pygame.font.Font,
    text: str,
    bg_color: tuple[int, int, int],
    fg_color: tuple[int, int, int],
    x: int,
    y: int,
    pad_x: int = 10,
    pad_y: int = 5,
) -> pygame.Rect:
    rendered = font.render(text, True, fg_color)
    rect = pygame.Rect(x, y, rendered.get_width() + pad_x * 2, rendered.get_height() + pad_y * 2)
    pygame.draw.rect(surface, bg_color, rect, border_radius=7)
    surface.blit(rendered, (rect.x + pad_x, rect.y + pad_y))
    return rect


def _draw_horizon_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    telem: Optional[TelemetryPacket],
    telem_alive: bool,
    font_title: pygame.font.Font,
    font_mono: pygame.font.Font,
    font_small: pygame.font.Font,
) -> None:
    pygame.draw.rect(surface, CARD_COLOR, rect, border_radius=12)
    pygame.draw.rect(surface, BORDER_COLOR, rect, width=1, border_radius=12)

    surface.blit(font_title.render("ATTITUDE", True, TEXT_MAIN), (rect.x + 16, rect.y + 12))

    h_rect = pygame.Rect(rect.x + 24, rect.y + 42, rect.width - 48, 178)
    cx, cy = h_rect.center

    roll_deg = telem.roll_deg if (telem is not None and telem_alive) else 0.0
    pitch_deg = telem.pitch_deg if (telem is not None and telem_alive) else 0.0
    yaw_deg = telem.yaw_deg if (telem is not None and telem_alive) else 0.0
    gx = telem.gx_dps if (telem is not None and telem_alive) else 0.0
    gy = telem.gy_dps if (telem is not None and telem_alive) else 0.0
    gz = telem.gz_dps if (telem is not None and telem_alive) else 0.0

    # Clipped artificial horizon
    surface.set_clip(h_rect)
    surface.fill(SKY_COLOR, h_rect)
    if telem is not None and telem_alive:
        roll_rad = math.radians(roll_deg)
        cos_r = math.cos(roll_rad)
        sin_r = math.sin(roll_rad)
        px_per_deg = 2.6
        pitch_offset = clamp(pitch_deg, -45.0, 45.0) * px_per_deg
        # Horizon center shifted perpendicular to horizon line
        hx = cx + sin_r * pitch_offset
        hy = cy + cos_r * pitch_offset
        span = 420.0
        depth = 420.0
        p1 = (hx - cos_r * span, hy + sin_r * span)
        p2 = (hx + cos_r * span, hy - sin_r * span)
        p3 = (p2[0] + sin_r * depth, p2[1] + cos_r * depth)
        p4 = (p1[0] + sin_r * depth, p1[1] + cos_r * depth)
        pygame.draw.polygon(surface, GROUND_COLOR, (p1, p2, p3, p4))
        pygame.draw.line(surface, (240, 246, 255), p1, p2, 2)

        # Pitch ladder lines
        for deg in (-30, -20, -10, 10, 20, 30):
            off = pitch_offset - deg * px_per_deg
            lx = cx + sin_r * off
            ly = cy + cos_r * off
            half_w = 24.0 if abs(deg) % 20 == 0 else 14.0
            a = (lx - cos_r * half_w, ly + sin_r * half_w)
            b = (lx + cos_r * half_w, ly - sin_r * half_w)
            pygame.draw.line(surface, (226, 232, 240), a, b, 1)
    else:
        surface.fill(WELL_COLOR, h_rect)
        msg = font_title.render("NO TELEMETRY", True, COLOR_GRAY)
        surface.blit(msg, (cx - msg.get_width() // 2, cy - msg.get_height() // 2))
    surface.set_clip(None)

    pygame.draw.rect(surface, (70, 82, 102), h_rect, width=1, border_radius=8)

    # Fixed aircraft reticle
    if telem is not None and telem_alive:
        pygame.draw.line(surface, COLOR_AMBER, (cx - 40, cy), (cx - 12, cy), 3)
        pygame.draw.line(surface, COLOR_AMBER, (cx + 12, cy), (cx + 40, cy), 3)
        pygame.draw.line(surface, COLOR_AMBER, (cx - 12, cy), (cx - 12, cy + 7), 3)
        pygame.draw.line(surface, COLOR_AMBER, (cx + 12, cy), (cx + 12, cy + 7), 3)
        pygame.draw.circle(surface, COLOR_AMBER, (cx, cy), 3)

    # Numeric Euler + Gyro readouts
    rpy = font_mono.render(f"R:{roll_deg:+6.1f}  P:{pitch_deg:+6.1f}  Y:{yaw_deg:+6.1f}", True, TEXT_MAIN)
    gyro = font_small.render(f"G(dps): {gx:+5.1f}  {gy:+5.1f}  {gz:+5.1f}", True, TEXT_MUTED)
    surface.blit(rpy, (rect.centerx - rpy.get_width() // 2, h_rect.bottom + 10))
    surface.blit(gyro, (rect.centerx - gyro.get_width() // 2, h_rect.bottom + 32))


def _draw_health_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    telem: Optional[TelemetryPacket],
    telem_alive: bool,
    font_title: pygame.font.Font,
    font_big: pygame.font.Font,
    font_mono: pygame.font.Font,
    font_small: pygame.font.Font,
) -> None:
    pygame.draw.rect(surface, CARD_COLOR, rect, border_radius=12)
    pygame.draw.rect(surface, BORDER_COLOR, rect, width=1, border_radius=12)

    surface.blit(font_title.render("HEALTH, POWER & BARO", True, TEXT_MAIN), (rect.x + 16, rect.y + 12))

    if telem is not None and telem_alive:
        st_name = STATE_NAMES.get(telem.state, f"ST_{telem.state}")
        st_colors = {
            0: (COLOR_GRAY, (10, 14, 18)),
            1: (COLOR_GREEN, (10, 14, 18)),
            2: (COLOR_AMBER, (10, 14, 18)),
            3: (COLOR_RED, TEXT_MAIN),
        }
        st_bg, st_fg = st_colors.get(telem.state, (COLOR_GRAY, TEXT_MAIN))
        flags_val = telem.flags
        batt_v = telem.batt_v
        curr_a = telem.curr_a
        alt_m = telem.baro_alt_m
        temp_c = telem.baro_temp_c
        rx_pps = telem.rc_rx_pps
    else:
        st_name, st_bg, st_fg = "OFFLINE", (55, 65, 81), TEXT_MUTED
        flags_val = 0
        batt_v = 0.0
        curr_a = 0.0
        alt_m = 0.0
        temp_c = 0.0
        rx_pps = 0

    st_w = font_small.size(st_name)[0] + 18
    _draw_pill(surface, font_small, st_name, st_bg, st_fg, rect.right - st_w - 14, rect.y + 10, pad_x=9, pad_y=4)

    # 7 subsystem flag pills
    fx = rect.x + 16
    fy = rect.y + 44
    for bit, label in FLAG_DEFS:
        on = bool(telem_alive and (flags_val & (1 << bit)))
        bg = COLOR_GREEN_DIM if on else (35, 43, 56)
        fg = TEXT_MAIN if on else COLOR_GRAY
        pr = _draw_pill(surface, font_small, label, bg, fg, fx, fy, pad_x=8, pad_y=4)
        fx = pr.right + 6

    # Battery readout (4S thresholds: >=14.8V green, >=13.8V amber, else red)
    cell_v = batt_v / 4.0 if batt_v > 1.0 else 0.0
    if not telem_alive:
        batt_color = TEXT_MUTED
    elif batt_v >= 14.8:
        batt_color = COLOR_GREEN
    elif batt_v >= 13.8:
        batt_color = COLOR_AMBER
    else:
        batt_color = COLOR_RED_BRIGHT

    batt_str = f"{batt_v:5.2f} V" if telem_alive else "--.-- V"
    cell_str = f"({cell_v:.2f} V/cell 4S)" if telem_alive else "(waiting for TELM)"
    curr_str = f"{curr_a:5.2f} A" if telem_alive else "--.-- A"

    batt_box = pygame.Rect(rect.x + 16, rect.y + 82, rect.width - 32, 76)
    pygame.draw.rect(surface, WELL_COLOR, batt_box, border_radius=8)
    pygame.draw.rect(surface, (50, 60, 76), batt_box, width=1, border_radius=8)
    surface.blit(font_big.render(batt_str, True, batt_color), (batt_box.x + 14, batt_box.y + 10))
    surface.blit(font_small.render(cell_str, True, TEXT_MUTED), (batt_box.x + 16, batt_box.y + 48))
    curr_lbl = font_big.render(curr_str, True, TEXT_MAIN if telem_alive else TEXT_MUTED)
    surface.blit(curr_lbl, (batt_box.right - curr_lbl.get_width() - 14, batt_box.y + 10))
    sub_i = font_small.render("CURRENT", True, TEXT_MUTED)
    surface.blit(sub_i, (batt_box.right - sub_i.get_width() - 16, batt_box.y + 48))

    # Baro + ESP RX stats row
    stat_y = rect.y + 174
    alt_str = f"{alt_m:+6.2f} m" if telem_alive else " --.-- m"
    tmp_str = f"{temp_c:5.1f} C" if telem_alive else " --.- C"
    pps_str = f"{rx_pps:3d} pps" if telem_alive else " -- pps"
    for idx, (lbl, val) in enumerate((("BARO ALT", alt_str), ("TEMP", tmp_str), ("ESP RX", pps_str))):
        sx = rect.x + 20 + idx * ((rect.width - 40) // 3)
        surface.blit(font_small.render(lbl, True, TEXT_MUTED), (sx, stat_y))
        surface.blit(font_mono.render(val, True, TEXT_MAIN if telem_alive else TEXT_MUTED), (sx, stat_y + 20))


def _draw_motors_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    telem: Optional[TelemetryPacket],
    telem_alive: bool,
    font_title: pygame.font.Font,
    font_mono: pygame.font.Font,
    font_small: pygame.font.Font,
) -> None:
    pygame.draw.rect(surface, CARD_COLOR, rect, border_radius=12)
    pygame.draw.rect(surface, BORDER_COLOR, rect, width=1, border_radius=12)

    surface.blit(font_title.render("MOTORS (1000-2000 us)", True, TEXT_MAIN), (rect.x + 16, rect.y + 12))

    motors = (
        (telem.m1_us, telem.m2_us, telem.m3_us, telem.m4_us)
        if (telem is not None and telem_alive)
        else (1000, 1000, 1000, 1000)
    )
    bar_h = 166
    bar_w = 50
    top_y = rect.y + 46
    spacing = (rect.width - 4 * bar_w) // 5

    for idx, us in enumerate(motors):
        bx = rect.x + spacing + idx * (bar_w + spacing)
        bar_rect = pygame.Rect(bx, top_y, bar_w, bar_h)
        pygame.draw.rect(surface, WELL_COLOR, bar_rect, border_radius=6)
        if telem_alive:
            norm = clamp((us - 1000.0) / 1000.0, 0.0, 1.0)
            if norm > 0.0:
                fh = int(bar_h * norm)
                color = COLOR_CYAN if norm < 0.65 else (COLOR_AMBER if norm < 0.85 else COLOR_RED)
                pygame.draw.rect(surface, color, (bx + 4, top_y + bar_h - fh, bar_w - 8, fh), border_radius=4)
        pygame.draw.rect(surface, (70, 82, 102), bar_rect, width=1, border_radius=6)

        lbl = font_mono.render(f"M{idx + 1}", True, TEXT_MAIN)
        surface.blit(lbl, (bx + bar_w // 2 - lbl.get_width() // 2, bar_rect.bottom + 8))
        val_txt = f"{us}" if telem_alive else "----"
        val_surf = font_small.render(val_txt, True, TEXT_MUTED)
        surface.blit(val_surf, (bx + bar_w // 2 - val_surf.get_width() // 2, bar_rect.bottom + 30))


def _draw_stick_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    title: str,
    x_label: str,
    y_label: str,
    x_val: float,
    y_val: float,
    font_title: pygame.font.Font,
    font_mono: pygame.font.Font,
    font_small: pygame.font.Font,
) -> None:
    pygame.draw.rect(surface, CARD_COLOR, rect, border_radius=12)
    pygame.draw.rect(surface, BORDER_COLOR, rect, width=1, border_radius=12)

    surface.blit(font_title.render(title, True, TEXT_MAIN), (rect.x + 16, rect.y + 12))

    box_size = min(rect.width - 70, rect.height - 92)
    cx = rect.centerx
    cy = rect.y + 44 + box_size // 2
    half = box_size // 2
    plot_rect = pygame.Rect(cx - half, cy - half, box_size, box_size)

    pygame.draw.rect(surface, WELL_COLOR, plot_rect, border_radius=10)
    pygame.draw.rect(surface, (55, 65, 81), plot_rect, width=1, border_radius=10)

    pygame.draw.line(surface, (45, 55, 72), (plot_rect.left + 8, cy), (plot_rect.right - 8, cy), 1)
    pygame.draw.line(surface, (45, 55, 72), (cx, plot_rect.top + 8), (cx, plot_rect.bottom - 8), 1)

    dz_r = max(4, int(half * STICK_DEADZONE))
    pygame.draw.circle(surface, (68, 82, 102), (cx, cy), dz_r, width=1)

    dot_x = int(cx + clamp(x_val, -1.0, 1.0) * (half - 11))
    dot_y = int(cy - clamp(y_val, -1.0, 1.0) * (half - 11))
    active = abs(x_val) > 0.0 or abs(y_val) > 0.0
    pygame.draw.line(surface, (38, 72, 98), (cx, cy), (dot_x, dot_y), 2)
    pygame.draw.circle(surface, COLOR_DOT if active else COLOR_GRAY, (dot_x, dot_y), 10)
    pygame.draw.circle(surface, TEXT_MAIN, (dot_x, dot_y), 10, width=2)

    y_hint = font_small.render(f"+{y_label}", True, TEXT_MUTED)
    surface.blit(y_hint, (cx - y_hint.get_width() // 2, plot_rect.top + 5))
    x_hint = font_small.render(f"+{x_label}", True, TEXT_MUTED)
    surface.blit(x_hint, (plot_rect.right - x_hint.get_width() - 6, cy + 5))

    readout = font_mono.render(f"{x_label}: {x_val:+.2f}   {y_label}: {y_val:+.2f}", True, TEXT_MAIN)
    surface.blit(readout, (cx - readout.get_width() // 2, plot_rect.bottom + 10))


def _draw_throttle_panel(
    surface: pygame.Surface,
    rect: pygame.Rect,
    tx_z: float,
    ghost_z: float,
    throttle_cap: float,
    lt: float,
    rt: float,
    armed: bool,
    killed: bool,
    throttle_mode: str,
    font_title: pygame.font.Font,
    font_mono: pygame.font.Font,
    font_small: pygame.font.Font,
) -> None:
    pygame.draw.rect(surface, CARD_COLOR, rect, border_radius=12)
    pygame.draw.rect(surface, BORDER_COLOR, rect, width=1, border_radius=12)

    title_surf = font_title.render("THROTTLE & TRIGGERS", True, TEXT_MAIN)
    surface.blit(title_surf, (rect.centerx - title_surf.get_width() // 2, rect.y + 12))

    gauge_w = 82
    gauge_h = 190
    gauge_x = rect.x + 48
    gauge_y = rect.y + 44
    gauge_rect = pygame.Rect(gauge_x, gauge_y, gauge_w, gauge_h)
    pygame.draw.rect(surface, WELL_COLOR, gauge_rect, border_radius=8)

    if (not armed or killed) and ghost_z > 0.0:
        gh = int(gauge_h * clamp(ghost_z, 0.0, 1.0))
        pygame.draw.rect(
            surface, COLOR_GHOST, (gauge_x + 4, gauge_y + gauge_h - gh, gauge_w - 8, gh), border_radius=5
        )

    if tx_z > 0.0:
        th = int(gauge_h * clamp(tx_z, 0.0, 1.0))
        fill_color = COLOR_GREEN if throttle_mode == "direct" else COLOR_AMBER
        if tx_z >= throttle_cap - 0.01:
            fill_color = COLOR_RED
        pygame.draw.rect(
            surface, fill_color, (gauge_x + 4, gauge_y + gauge_h - th, gauge_w - 8, th), border_radius=5
        )

    cap_y = gauge_y + int(gauge_h * (1.0 - clamp(throttle_cap, 0.0, 1.0)))
    pygame.draw.line(surface, COLOR_RED, (gauge_x - 6, cap_y), (gauge_x + gauge_w + 6, cap_y), 3)
    cap_lbl = font_small.render(f"CAP {int(round(throttle_cap * 100))}%", True, COLOR_RED)
    surface.blit(cap_lbl, (gauge_x + gauge_w // 2 - cap_lbl.get_width() // 2, cap_y - 16))

    pygame.draw.rect(surface, (70, 82, 102), gauge_rect, width=1, border_radius=8)

    tx_lbl = font_mono.render(f"TX {tx_z * 100:5.1f}%", True, TEXT_MAIN)
    surface.blit(tx_lbl, (gauge_x + gauge_w // 2 - tx_lbl.get_width() // 2, gauge_rect.bottom + 8))
    if not armed or killed:
        raw_lbl = font_small.render(f"RAW {ghost_z * 100:4.0f}%", True, TEXT_MUTED)
        surface.blit(raw_lbl, (gauge_x + gauge_w // 2 - raw_lbl.get_width() // 2, gauge_rect.bottom + 28))

    trig_w = 40
    lt_x = rect.right - 130
    rt_x = rect.right - 72
    for label, bx, val, color in (("LT", lt_x, lt, COLOR_AMBER), ("RT", rt_x, rt, COLOR_CYAN)):
        bar_rect = pygame.Rect(bx, gauge_y, trig_w, gauge_h)
        pygame.draw.rect(surface, WELL_COLOR, bar_rect, border_radius=6)
        if val > 0.0:
            fh = int(gauge_h * clamp(val, 0.0, 1.0))
            pygame.draw.rect(surface, color, (bx + 3, gauge_y + gauge_h - fh, trig_w - 6, fh), border_radius=4)
        pygame.draw.rect(surface, (70, 82, 102), bar_rect, width=1, border_radius=6)
        lbl = font_mono.render(label, True, TEXT_MAIN)
        surface.blit(lbl, (bx + trig_w // 2 - lbl.get_width() // 2, bar_rect.bottom + 8))
        pct = font_small.render(f"{int(round(val * 100))}%", True, TEXT_MUTED)
        surface.blit(pct, (bx + trig_w // 2 - pct.get_width() // 2, bar_rect.bottom + 28))


def main() -> None:
    args = parse_args()
    esp = (args.host, args.port)
    throttle_cap = clamp(args.cap, CAP_MIN_CLI, CAP_MAX_CLI)
    throttle_mode = args.mode

    print("Starting Drone Groundstation Cockpit v2...")
    print(f"Uplink UDP: {args.host}:{args.port} ({SEND_HZ} Hz) | Telemetry listen UDP: 0.0.0.0:{args.telem_port}")

    pygame.init()
    pygame.font.init()
    pygame.joystick.init()
    pygame.display.set_caption("Drone Groundstation v2 — Cockpit")
    screen = pygame.display.set_mode((WIN_W, WIN_H))

    font_title = pygame.font.SysFont("consolas,segoeui,arial", 15, bold=True)
    font_header = pygame.font.SysFont("consolas,segoeui,arial", 17, bold=True)
    font_big = pygame.font.SysFont("consolas,couriernew,monospace", 26, bold=True)
    font_pill = pygame.font.SysFont("consolas,segoeui,arial", 13, bold=True)
    font_mono = pygame.font.SysFont("consolas,couriernew,monospace", 14, bold=False)
    font_small = pygame.font.SysFont("consolas,segoeui,arial", 11, bold=False)

    joystick = init_joystick(None)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", args.telem_port))
    sock.setblocking(False)

    log_dir = Path(__file__).resolve().parent / "logs"
    logger = CsvFlightLogger(log_dir, enabled=not args.no_log)

    # Control & safety state
    seq = 0
    armed = False
    killed = False
    z_hold = 0.0
    kbd_direct_z = 0.0
    kbd_roll = 0.0
    kbd_pitch = 0.0
    kbd_yaw = 0.0

    # Xbox disconnect tracking
    was_gp_connected = False
    gp_lost_alert = False

    # Arm / edge tracking
    arm_hold_start: Optional[float] = None
    arm_hold_fired = False
    arm_zero_warned = False
    prev_btn = {"a": False, "b": False, "x": False, "y": False, "back": False, "hat_y": 0}

    # Event repeat slot
    pending_event = EVENT_NONE
    pending_frames = 0
    last_sent_event = EVENT_NONE
    last_nonzero_event = EVENT_NONE

    # Telemetry stats
    latest_telem: Optional[TelemetryPacket] = None
    last_telem_rx = 0.0
    telem_ok_window = 0
    telem_pps = 0
    telem_bad_total = 0

    # Toast
    toast_text = ""
    toast_color = COLOR_AMBER
    toast_until = 0.0

    def show_toast(msg: str, color: tuple[int, int, int] = COLOR_AMBER, duration: float = TOAST_DURATION_S) -> None:
        nonlocal toast_text, toast_color, toast_until
        toast_text = msg
        toast_color = color
        toast_until = time.monotonic() + duration

    def queue_event(event_id: int, force_preempt: bool = False) -> None:
        nonlocal pending_event, pending_frames
        if event_id == EVENT_NONE:
            return
        if force_preempt or pending_event != EVENT_ABORT_CMD or pending_frames <= 0:
            pending_event = event_id
            pending_frames = EVENT_REPEAT_FRAMES

    def trigger_kill(reason: str) -> None:
        nonlocal armed, killed, z_hold, kbd_direct_z, arm_hold_start, arm_hold_fired
        armed = False
        killed = True
        z_hold = 0.0
        kbd_direct_z = 0.0
        arm_hold_start = None
        arm_hold_fired = False
        queue_event(EVENT_ABORT_CMD, force_preempt=True)
        show_toast(f"KILL / ABORT ({reason})", COLOR_RED_BRIGHT, 3.0)

    def try_toggle_mode() -> None:
        nonlocal throttle_mode, z_hold, kbd_direct_z
        if armed:
            show_toast("Disarm first to switch throttle mode", COLOR_AMBER)
            return
        throttle_mode = "hold" if throttle_mode == "direct" else "direct"
        z_hold = 0.0
        kbd_direct_z = 0.0
        label = "HOLD (INTEGRATOR)" if throttle_mode == "hold" else "DIRECT (RT)"
        show_toast(f"Throttle mode -> {label}", COLOR_CYAN, 2.0)

    def adjust_cap(delta: float) -> None:
        nonlocal throttle_cap, z_hold, kbd_direct_z
        new_cap = round(clamp(throttle_cap + delta, CAP_MIN_UI, CAP_MAX_UI), 2)
        if new_cap != throttle_cap:
            throttle_cap = new_cap
            z_hold = clamp(z_hold, 0.0, throttle_cap)
            kbd_direct_z = clamp(kbd_direct_z, 0.0, throttle_cap)
            show_toast(f"Throttle cap -> {int(round(throttle_cap * 100))}%", COLOR_CYAN, 1.5)

    def try_arm(raw_z: float, rt: float, source_label: str) -> None:
        nonlocal armed, killed, z_hold, kbd_direct_z
        if armed:
            return
        rt_check = (throttle_mode == "direct" and rt > ARM_ZERO_RT_TOL)
        if raw_z > ARM_ZERO_Z_TOL or rt_check:
            show_toast("ZERO THROTTLE TO ARM (release RT / set z=0)", COLOR_RED_BRIGHT, 2.5)
            return
        armed = True
        killed = False
        z_hold = 0.0
        kbd_direct_z = 0.0
        queue_event(EVENT_ARM_CMD)
        show_toast(f"ARMED ({source_label})", COLOR_GREEN, 2.0)

    def toggle_logging() -> None:
        if logger.is_recording:
            logger.stop()
            logger.enabled = False
            show_toast("CSV logging STOPPED", COLOR_AMBER, 2.0)
        else:
            logger.enabled = True
            path = logger.start()
            show_toast(f"CSV LOG -> {path.name}", COLOR_GREEN, 2.5)

    period_s = 1.0 / SEND_HZ
    next_tick = time.monotonic()
    last_loop_time = next_tick
    tx_this_second = 0
    tx_pps = 0
    second_start = next_tick
    last_log_time = 0.0

    try:
        while True:
            now = time.monotonic()
            dt = clamp(now - last_loop_time, 0.0, 0.1)
            last_loop_time = now

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    raise KeyboardInterrupt
                if event.type in (pygame.JOYDEVICEADDED, pygame.JOYDEVICEREMOVED):
                    joystick = init_joystick(joystick)
                if event.type == pygame.KEYDOWN:
                    # Strictly ignore Windows OS key-repeat spam for discrete commands
                    if getattr(event, "repeat", False):
                        continue
                    if event.key in (pygame.K_SPACE, pygame.K_ESCAPE):
                        trigger_kill("KEY")
                    elif event.key == pygame.K_r:
                        gp_now = read_gamepad(joystick)
                        cur_raw_z = kbd_direct_z if throttle_mode == "direct" else z_hold
                        if gp_now.connected and throttle_mode == "direct":
                            cur_raw_z = gp_now.rt * throttle_cap
                        try_arm(cur_raw_z, gp_now.rt, "KEY R")
                    elif event.key == pygame.K_m:
                        try_toggle_mode()
                    elif event.key == pygame.K_l:
                        toggle_logging()
                    elif event.key == pygame.K_LEFTBRACKET:
                        adjust_cap(-CAP_STEP)
                    elif event.key == pygame.K_RIGHTBRACKET:
                        adjust_cap(CAP_STEP)
                    elif event.key in (pygame.K_0, pygame.K_BACKSPACE):
                        z_hold = 0.0
                        kbd_direct_z = 0.0
                        show_toast("Throttle zeroed", COLOR_CYAN, 1.2)
                    elif event.key == pygame.K_1:
                        queue_event(EVENT_STABILIZE_CMD)
                    elif event.key == pygame.K_2:
                        queue_event(EVENT_ALT_HOLD_CMD)
                    elif event.key == pygame.K_3:
                        queue_event(EVENT_LAND_CMD)

            # Auto-reattach if controller came back without firing JOYDEVICEADDED
            if joystick is None and pygame.joystick.get_count() > 0:
                joystick = init_joystick(None)

            gp = read_gamepad(joystick)

            # Hot-disconnect / reconnect transition handling
            if was_gp_connected and not gp.connected:
                joystick = None
                gp_lost_alert = True
                kbd_roll = 0.0
                kbd_pitch = 0.0
                kbd_yaw = 0.0
                if throttle_mode == "direct":
                    kbd_direct_z = 0.0
                show_toast("XBOX DISCONNECTED - KEYBD ACTIVE", COLOR_RED_BRIGHT, 5.0)
            elif not was_gp_connected and gp.connected:
                if gp_lost_alert:
                    show_toast("XBOX RECONNECTED", COLOR_GREEN, 2.5)
                gp_lost_alert = False
            was_gp_connected = gp.connected

            # Gamepad edge-triggered buttons
            if gp.connected:
                if gp.btn_b and not prev_btn["b"]:
                    trigger_kill("B")
                if gp.btn_back and not prev_btn["back"]:
                    try_toggle_mode()
                if gp.btn_a and not prev_btn["a"]:
                    queue_event(EVENT_STABILIZE_CMD)
                if gp.btn_x and not prev_btn["x"]:
                    queue_event(EVENT_ALT_HOLD_CMD)
                if gp.btn_y and not prev_btn["y"]:
                    queue_event(EVENT_LAND_CMD)
                if gp.hat_y == 1 and prev_btn["hat_y"] != 1:
                    adjust_cap(CAP_STEP)
                elif gp.hat_y == -1 and prev_btn["hat_y"] != -1:
                    adjust_cap(-CAP_STEP)

            prev_btn["a"] = gp.btn_a
            prev_btn["b"] = gp.btn_b
            prev_btn["x"] = gp.btn_x
            prev_btn["y"] = gp.btn_y
            prev_btn["back"] = gp.btn_back
            prev_btn["hat_y"] = gp.hat_y

            # Smooth keyboard axis ramping (immune to OS key-repeat jitter)
            keys = pygame.key.get_pressed()
            target_roll = float(keys[pygame.K_d]) - float(keys[pygame.K_a])
            target_pitch = float(keys[pygame.K_w]) - float(keys[pygame.K_s])
            target_yaw = float(keys[pygame.K_RIGHT]) - float(keys[pygame.K_LEFT])
            kbd_z_dir = float(keys[pygame.K_UP]) - float(keys[pygame.K_DOWN])

            kbd_roll = ramp_axis(kbd_roll, target_roll, dt)
            kbd_pitch = ramp_axis(kbd_pitch, target_pitch, dt)
            kbd_yaw = ramp_axis(kbd_yaw, target_yaw, dt)

            roll = clamp(gp.right_x if abs(gp.right_x) > 0.0 else kbd_roll, -1.0, 1.0)
            pitch = clamp(gp.right_y if abs(gp.right_y) > 0.0 else kbd_pitch, -1.0, 1.0)
            yaw = clamp(gp.left_x if abs(gp.left_x) > 0.0 else kbd_yaw, -1.0, 1.0)

            # Throttle computation (hold mode preserves z_hold across transient Xbox disconnect)
            if throttle_mode == "direct":
                if gp.connected:
                    raw_throttle = gp.rt * throttle_cap
                    kbd_direct_z = 0.0
                else:
                    if kbd_z_dir != 0.0:
                        kbd_direct_z = clamp(kbd_direct_z + kbd_z_dir * Z_RATE_PER_SEC * dt, 0.0, throttle_cap)
                    raw_throttle = kbd_direct_z
            else:
                z_rate = (gp.left_y + (gp.rt - gp.lt)) if gp.connected else 0.0
                if abs(z_rate) == 0.0 and kbd_z_dir != 0.0:
                    z_rate = kbd_z_dir
                z_rate = clamp(z_rate, -1.0, 1.0)
                if armed and not killed:
                    z_hold = clamp(z_hold + z_rate * Z_RATE_PER_SEC * dt, 0.0, throttle_cap)
                    raw_throttle = z_hold
                else:
                    z_hold = 0.0
                    raw_throttle = 0.0

            # LB + RB hold to arm (1.0 s)
            arm_progress = 0.0
            if gp.connected and gp.btn_lb and gp.btn_rb:
                if arm_hold_start is None:
                    arm_hold_start = now
                    arm_hold_fired = False
                    arm_zero_warned = False
                elapsed = now - arm_hold_start
                arm_progress = clamp(elapsed / ARM_HOLD_S, 0.0, 1.0)
                if not arm_hold_fired and elapsed >= ARM_HOLD_S:
                    if not armed:
                        rt_check = (throttle_mode == "direct" and gp.rt > ARM_ZERO_RT_TOL)
                        if raw_throttle > ARM_ZERO_Z_TOL or rt_check:
                            if not arm_zero_warned:
                                show_toast("ZERO THROTTLE TO ARM (release RT)", COLOR_RED_BRIGHT, 2.5)
                                arm_zero_warned = True
                        else:
                            try_arm(raw_throttle, gp.rt, "LB+RB")
                    arm_hold_fired = True
            else:
                arm_hold_start = None
                arm_hold_fired = False
                arm_zero_warned = False

            # Safety interlock: force outgoing z=0.0 whenever disarmed or killed
            tx_z = clamp(raw_throttle, 0.0, throttle_cap) if (armed and not killed) else 0.0

            if pending_frames > 0 and pending_event != EVENT_NONE:
                event_mode = pending_event
                pending_frames -= 1
                if pending_frames == 0:
                    pending_event = EVENT_NONE
            else:
                event_mode = EVENT_NONE

            packet = build_control_packet(seq, roll, pitch, tx_z, yaw, event_mode)
            sock.sendto(packet, esp)
            seq = (seq + 1) & 0xFFFF
            last_sent_event = event_mode
            if event_mode != EVENT_NONE:
                last_nonzero_event = event_mode

            # Drain incoming telemetry packets on the same 14551 socket (Windows firewall friendly)
            new_telem: Optional[TelemetryPacket] = None
            while True:
                try:
                    raw_t, _ = sock.recvfrom(256)
                except (BlockingIOError, OSError):
                    break
                parsed_t = parse_telemetry_packet(raw_t)
                if parsed_t is None:
                    telem_bad_total += 1
                    continue
                new_telem = parsed_t
                telem_ok_window += 1
                last_telem_rx = now
                if logger.enabled:
                    logger.log(time.time(), parsed_t, roll, pitch, tx_z, yaw, event_mode)

            if new_telem is not None:
                latest_telem = new_telem

            telem_alive = (latest_telem is not None) and ((now - last_telem_rx) < TELEM_TIMEOUT_S)

            tx_this_second += 1
            if now - second_start >= 1.0:
                tx_pps = tx_this_second
                telem_pps = telem_ok_window
                tx_this_second = 0
                telem_ok_window = 0
                second_start = now

            if now - last_log_time >= 0.25:
                src = "XBOX" if gp.connected else ("LOST!" if gp_lost_alert else "KEYBD")
                st = "KILLED" if killed else ("ARMED" if armed else "DISARM")
                t_str = f"T={telem_pps:2d}pps" if telem_alive else "T=OFF   "
                print(
                    f"\r[{st:<6}] seq={seq:5d} tx={tx_pps:2d}pps {t_str} bad={telem_bad_total} "
                    f"src={src:<5} R={roll:+.2f} P={pitch:+.2f} Z={tx_z:.2f} Y={yaw:+.2f}".ljust(118),
                    end="",
                    flush=True,
                )
                last_log_time = now

            # =========================
            # Render Cockpit (1180 x 720)
            # =========================
            screen.fill(BG_COLOR)

            # Header bar
            header_rect = pygame.Rect(16, 12, WIN_W - 32, 60)
            pygame.draw.rect(screen, CARD_COLOR, header_rect, border_radius=12)
            pygame.draw.rect(screen, BORDER_COLOR, header_rect, width=1, border_radius=12)

            screen.blit(font_header.render("DRONE COCKPIT v2", True, TEXT_MAIN), (30, 20))
            sub_txt = font_small.render(
                f"{args.host}:{args.port}  |  TX {tx_pps:2d} pps  |  TELM {telem_pps:2d} pps  |  seq {seq:5d}",
                True,
                TEXT_MUTED,
            )
            screen.blit(sub_txt, (30, 44))

            px = header_rect.right - 12
            if killed:
                state_lbl, state_bg = "KILLED / ABORT", COLOR_RED
            elif armed:
                state_lbl, state_bg = "ARMED", COLOR_GREEN
            else:
                state_lbl, state_bg = "DISARMED", COLOR_GRAY
            px -= font_pill.size(state_lbl)[0] + 20
            _draw_pill(screen, font_pill, state_lbl, state_bg, (10, 14, 18), px, 29)

            cap_lbl = f"CAP {int(round(throttle_cap * 100))}%"
            px -= font_pill.size(cap_lbl)[0] + 28
            _draw_pill(screen, font_pill, cap_lbl, (55, 65, 81), TEXT_MAIN, px, 29)

            mode_lbl = "DIRECT (RT)" if throttle_mode == "direct" else "HOLD (INT)"
            mode_bg = (14, 116, 144) if throttle_mode == "direct" else (180, 83, 9)
            px -= font_pill.size(mode_lbl)[0] + 28
            _draw_pill(screen, font_pill, mode_lbl, mode_bg, TEXT_MAIN, px, 29)

            if gp.connected:
                src_lbl, src_bg = f"XBOX: {gp.name[:16]}", COLOR_GREEN_DIM
            elif gp_lost_alert:
                src_lbl, src_bg = "XBOX LOST -> KEYBD", COLOR_RED
            else:
                src_lbl, src_bg = "KEYBOARD", (146, 64, 14)
            px -= font_pill.size(src_lbl)[0] + 28
            _draw_pill(screen, font_pill, src_lbl, src_bg, TEXT_MAIN, px, 29)

            t_lbl = f"TELM {telem_pps:2d}Hz" if telem_alive else "TELM OFF"
            t_bg = COLOR_GREEN_DIM if telem_alive else (55, 65, 81)
            px -= font_pill.size(t_lbl)[0] + 28
            _draw_pill(screen, font_pill, t_lbl, t_bg, TEXT_MAIN if telem_alive else TEXT_MUTED, px, 29)

            if logger.is_recording:
                log_lbl = f"LOG REC ({logger.row_count})"
                px -= font_pill.size(log_lbl)[0] + 28
                _draw_pill(screen, font_pill, log_lbl, (153, 27, 27), TEXT_MAIN, px, 29)

            # Top Row: Telemetry HUD
            top_y = 84
            top_h = 278
            _draw_horizon_panel(
                screen, pygame.Rect(16, top_y, 356, top_h),
                latest_telem, telem_alive, font_title, font_mono, font_small,
            )
            _draw_health_panel(
                screen, pygame.Rect(386, top_y, 444, top_h),
                latest_telem, telem_alive, font_title, font_big, font_mono, font_small,
            )
            _draw_motors_panel(
                screen, pygame.Rect(844, top_y, 320, top_h),
                latest_telem, telem_alive, font_title, font_mono, font_small,
            )

            # Bottom Row: Controls
            bot_y = 374
            bot_h = 258
            _draw_stick_panel(
                screen, pygame.Rect(16, bot_y, 380, bot_h),
                "LEFT STICK (YAW / CLIMB)", "YAW", "CLIMB",
                yaw, gp.left_y if gp.connected else kbd_z_dir,
                font_title, font_mono, font_small,
            )
            _draw_throttle_panel(
                screen, pygame.Rect(410, bot_y, 360, bot_h),
                tx_z, raw_throttle, throttle_cap, gp.lt, gp.rt,
                armed, killed, throttle_mode,
                font_title, font_mono, font_small,
            )
            _draw_stick_panel(
                screen, pygame.Rect(784, bot_y, 380, bot_h),
                "RIGHT STICK (ROLL / PITCH)", "ROLL", "PITCH",
                roll, pitch,
                font_title, font_mono, font_small,
            )

            # Footer
            footer_rect = pygame.Rect(16, 644, WIN_W - 32, 64)
            pygame.draw.rect(screen, CARD_COLOR, footer_rect, border_radius=12)
            pygame.draw.rect(screen, BORDER_COLOR, footer_rect, width=1, border_radius=12)

            tx_evt_name = EVENT_NAMES.get(last_sent_event, str(last_sent_event))
            last_evt_name = EVENT_NAMES.get(last_nonzero_event, str(last_nonzero_event))
            screen.blit(
                font_mono.render(f"TX EVT: {tx_evt_name:<10}  LAST CMD: {last_evt_name:<10}", True, TEXT_MAIN),
                (30, 651),
            )

            if arm_progress > 0.0 and not armed:
                bar_rect = pygame.Rect(580, 652, 300, 14)
                pygame.draw.rect(screen, WELL_COLOR, bar_rect, border_radius=5)
                pygame.draw.rect(
                    screen, COLOR_GREEN, (bar_rect.x, bar_rect.y, int(bar_rect.width * arm_progress), bar_rect.height),
                    border_radius=5,
                )
                pygame.draw.rect(screen, BORDER_COLOR, bar_rect, width=1, border_radius=5)
                screen.blit(
                    font_small.render(f"HOLD LB+RB TO ARM ({int(arm_progress * 100)}%)", True, TEXT_MAIN),
                    (bar_rect.right + 10, 652),
                )
            elif now < toast_until and toast_text:
                toast_surf = font_pill.render(toast_text, True, toast_color)
                screen.blit(toast_surf, (footer_rect.right - toast_surf.get_width() - 18, 651))

            pygame.draw.line(screen, BORDER_COLOR, (28, 672), (footer_rect.right - 28, 672), 1)
            screen.blit(
                font_small.render(
                    "XBOX:  L-Stick Yaw/Climb | R-Stick Roll/Pitch | RT Throttle (LT down Hold) | "
                    "LB+RB (1s) Arm | B KILL | View Mode | D-Pad Up/Dn Cap | A Stab / X Alt / Y Land",
                    True, TEXT_MUTED,
                ),
                (30, 677),
            )
            screen.blit(
                font_small.render(
                    "KEYBD: WASD Roll/Pitch (ramped) | Left/Right Yaw | Up/Down Throttle | "
                    "R Arm | Space/Esc KILL | M Mode | L CSV Log | [ / ] Cap | 0 Zero | 1/2/3 Modes",
                    True, TEXT_MUTED,
                ),
                (30, 692),
            )

            pygame.display.flip()

            next_tick += period_s
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
            else:
                next_tick = time.monotonic()

    except KeyboardInterrupt:
        print("\nStopping Drone Groundstation Cockpit v2...")
    finally:
        logger.stop()
        sock.close()
        pygame.quit()


if __name__ == "__main__":
    main()
