"""Portable Python mirror of sim/flight_controller.hpp (1-to-1 formulas & defaults).

Right-handed V3 PCB body frame (ESP32 / +Y_pcb facing FORWARD):
  +X_pcb = Right, +Y_pcb = Forward (Nose), +Z_pcb = Up
  roll_deg / roll_rate_dps   : rotation about +Y_pcb (right wing DOWN > 0)
  pitch_deg / pitch_rate_dps : rotation about +X_pcb (nose UP > 0)
  yaw_rate_dps               : rotation about +Z_pcb (nose LEFT / CCW from above > 0)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math

MAX_DT_S = 0.05  # 50 ms cap prevents huge I jumps after pauses


def clampf(value: float, lo: float, hi: float) -> float:
    if value < lo:
        return lo
    if value > hi:
        return hi
    return value


@dataclass
class PidConfig:
    kp: float = 0.0
    ki: float = 0.0
    kd: float = 0.0
    d_cutoff_hz: float = 20.0
    i_limit: float = 0.12
    out_limit: float = 0.30


class PidController:
    """Single-axis PID with D-on-measurement, dt-invariant LPF, and anti-windup."""

    def __init__(self, cfg: PidConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else PidConfig()
        self.integral: float = 0.0
        self.prev_measurement: float = 0.0
        self.d_filtered: float = 0.0
        self.has_prev: bool = False

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_measurement = 0.0
        self.d_filtered = 0.0
        self.has_prev = False

    def step(
        self,
        setpoint: float,
        measurement: float,
        dt_s: float,
        allow_i: bool = True,
    ) -> float:
        if (
            not math.isfinite(setpoint)
            or not math.isfinite(measurement)
            or not math.isfinite(dt_s)
        ):
            return 0.0
        if dt_s <= 1.0e-5:
            return 0.0
        if dt_s > MAX_DT_S:
            dt_s = MAX_DT_S

        error = setpoint - measurement
        p_term = self.cfg.kp * error

        # Derivative-on-measurement: minus sign opposes rapid rate changes.
        if self.has_prev:
            raw_d = -(measurement - self.prev_measurement) / dt_s
            if self.cfg.d_cutoff_hz > 0.0:
                rc = 1.0 / (2.0 * math.pi * self.cfg.d_cutoff_hz)
                alpha = dt_s / (rc + dt_s)
                self.d_filtered += alpha * (raw_d - self.d_filtered)
            else:
                self.d_filtered = raw_d
            d_term = self.cfg.kd * self.d_filtered
        else:
            # First tick after reset: seed prev_measurement without a startup spike.
            self.d_filtered = 0.0
            self.has_prev = True
            d_term = 0.0
        self.prev_measurement = measurement

        # Conditional anti-windup: freeze integral only if pushing deeper into saturation.
        candidate_i = self.integral
        if allow_i and self.cfg.ki > 0.0:
            current_total = p_term + (self.cfg.ki * self.integral) + d_term
            sat_high = (current_total >= self.cfg.out_limit) and (error > 0.0)
            sat_low = (current_total <= -self.cfg.out_limit) and (error < 0.0)
            if not sat_high and not sat_low:
                max_integral_state = self.cfg.i_limit / self.cfg.ki
                candidate_i = clampf(
                    self.integral + error * dt_s,
                    -max_integral_state,
                    max_integral_state,
                )
        self.integral = candidate_i

        i_term = self.cfg.ki * self.integral
        output = p_term + i_term + d_term
        return clampf(output, -self.cfg.out_limit, self.cfg.out_limit)


@dataclass
class ControlConfig:
    max_angle_deg: float = 25.0
    kp_angle_roll: float = 4.5
    kp_angle_pitch: float = 4.5

    max_rate_dps: float = 180.0
    max_yaw_rate_dps: float = 120.0

    roll_rate: PidConfig = field(
        default_factory=lambda: PidConfig(0.0010, 0.0006, 0.000045, 20.0, 0.12, 0.30)
    )
    pitch_rate: PidConfig = field(
        default_factory=lambda: PidConfig(0.0010, 0.0006, 0.000045, 20.0, 0.12, 0.30)
    )
    yaw_rate: PidConfig = field(
        default_factory=lambda: PidConfig(0.0030, 0.0015, 0.0, 15.0, 0.10, 0.25)
    )

    min_active_throttle: float = 0.05
    idle_spin_throttle: float = 0.08
    max_throttle: float = 0.72
    enable_desaturation: bool = True


@dataclass
class ControlInput:
    armed: bool = False
    rc_roll: float = 0.0
    rc_pitch: float = 0.0
    rc_yaw: float = 0.0
    rc_throttle: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_rate_dps: float = 0.0
    pitch_rate_dps: float = 0.0
    yaw_rate_dps: float = 0.0


@dataclass
class ControlOutput:
    motor: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    target_roll_rate_dps: float = 0.0
    target_pitch_rate_dps: float = 0.0
    target_yaw_rate_dps: float = 0.0
    u_roll: float = 0.0
    u_pitch: float = 0.0
    u_yaw: float = 0.0
    saturated: bool = False


def make_input_from_v3_imu(
    armed: bool,
    rc_roll: float,
    rc_pitch: float,
    rc_yaw: float,
    rc_throttle: float,
    imu_roll_deg: float,
    imu_pitch_deg: float,
    imu_gx_dps: float,
    imu_gy_dps: float,
    imu_gz_dps: float,
) -> ControlInput:
    """Map firmware/src/sensors.cpp Euler/Gyro labels to body frame (ESP32 = front).

    In sensors.cpp, rotation about +X_pcb (right) is named roll_deg and rotation
    about +Y_pcb (forward) is named pitch_deg. Therefore X and Y swap:
      body pitch (nose up > 0)        = +imu_roll_deg,  rate = +imu_gx_dps
      body roll  (right wing down >0) = +imu_pitch_deg, rate = +imu_gy_dps
      body yaw   (CCW nose left > 0)  = +imu_yaw_deg,   rate = +imu_gz_dps
    """
    return ControlInput(
        armed=armed,
        rc_roll=rc_roll,
        rc_pitch=rc_pitch,
        rc_yaw=rc_yaw,
        rc_throttle=rc_throttle,
        pitch_deg=imu_roll_deg,
        roll_deg=imu_pitch_deg,
        pitch_rate_dps=imu_gx_dps,
        roll_rate_dps=imu_gy_dps,
        yaw_rate_dps=imu_gz_dps,
    )


class FlightController:
    """Cascaded Angle-P -> Rate-PID -> Props-In X-Quad mixer."""

    def __init__(self, cfg: ControlConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else ControlConfig()
        self.roll_pid = PidController(self.cfg.roll_rate)
        self.pitch_pid = PidController(self.cfg.pitch_rate)
        self.yaw_pid = PidController(self.cfg.yaw_rate)

    def set_config(self, cfg: ControlConfig) -> None:
        self.cfg = cfg
        self.roll_pid.cfg = cfg.roll_rate
        self.pitch_pid.cfg = cfg.pitch_rate
        self.yaw_pid.cfg = cfg.yaw_rate

    def reset(self) -> None:
        self.roll_pid.reset()
        self.pitch_pid.reset()
        self.yaw_pid.reset()

    def update(self, inp: ControlInput, dt_s: float) -> ControlOutput:
        out = ControlOutput()

        rc_throttle = clampf(inp.rc_throttle, 0.0, 1.0)
        if not inp.armed or rc_throttle < self.cfg.min_active_throttle:
            self.reset()
            return out

        # 1. Clamp pilot sticks and compute outer-loop angle targets.
        rc_roll = clampf(inp.rc_roll, -1.0, 1.0)
        rc_pitch = clampf(inp.rc_pitch, -1.0, 1.0)
        rc_yaw = clampf(inp.rc_yaw, -1.0, 1.0)

        target_roll_deg = rc_roll * self.cfg.max_angle_deg
        target_pitch_deg = rc_pitch * self.cfg.max_angle_deg

        # 2. Outer Angle-P loop -> target angular rates (deg/s).
        out.target_roll_rate_dps = clampf(
            (target_roll_deg - inp.roll_deg) * self.cfg.kp_angle_roll,
            -self.cfg.max_rate_dps,
            self.cfg.max_rate_dps,
        )
        out.target_pitch_rate_dps = clampf(
            (target_pitch_deg - inp.pitch_deg) * self.cfg.kp_angle_pitch,
            -self.cfg.max_rate_dps,
            self.cfg.max_rate_dps,
        )
        out.target_yaw_rate_dps = rc_yaw * self.cfg.max_yaw_rate_dps

        # 3. Inner Rate-PID loop -> symmetric mixer commands.
        allow_i = rc_throttle >= self.cfg.idle_spin_throttle
        out.u_roll = self.roll_pid.step(out.target_roll_rate_dps, inp.roll_rate_dps, dt_s, allow_i)
        out.u_pitch = self.pitch_pid.step(out.target_pitch_rate_dps, inp.pitch_rate_dps, dt_s, allow_i)
        out.u_yaw = self.yaw_pid.step(out.target_yaw_rate_dps, inp.yaw_rate_dps, dt_s, allow_i)

        # 4. Props-In X-Quad Mixer (verified against V3 PCB corner headers):
        #      M1 (GPIO1, Rear-Left,  CCW): T - P + R - Y
        #      M2 (GPIO2, Front-Left, CW ): T + P + R + Y
        #      M3 (GPIO3, Rear-Right, CW ): T - P - R + Y
        #      M4 (GPIO4, Front-Right,CCW): T + P - R - Y
        throttle = clampf(rc_throttle, self.cfg.idle_spin_throttle, self.cfg.max_throttle)
        raw = [
            throttle - out.u_pitch + out.u_roll - out.u_yaw,  # M1: RL CCW
            throttle + out.u_pitch + out.u_roll + out.u_yaw,  # M2: FL CW
            throttle - out.u_pitch - out.u_roll + out.u_yaw,  # M3: RR CW
            throttle + out.u_pitch - out.u_roll - out.u_yaw,  # M4: FR CCW
        ]

        # 5. Optional throttle-shift desaturation preserves differential torques.
        min_m = min(raw)
        max_m = max(raw)
        hit_high = max_m > self.cfg.max_throttle
        hit_low = min_m < self.cfg.idle_spin_throttle
        out.saturated = hit_high or hit_low

        if self.cfg.enable_desaturation and out.saturated:
            if hit_high:
                shift = max_m - self.cfg.max_throttle
                raw = [m - shift for m in raw]
            elif hit_low:
                shift = self.cfg.idle_spin_throttle - min_m
                raw = [m + shift for m in raw]

        out.motor = [
            clampf(m, self.cfg.idle_spin_throttle, self.cfg.max_throttle) for m in raw
        ]
        return out
