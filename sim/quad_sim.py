"""Rigid-body X-Quad simulator & interactive pygame visualizer for TOP/GND FC V3.

Usage:
  python sim/quad_sim.py --headless   # Run step/disturbance/desat/PWM benchmark
  python sim/quad_sim.py              # Launch interactive pygame simulator

Controls (interactive mode):
  W / S       Pitch (W = nose down / forward, S = nose up / back)
  A / D       Roll  (A = roll left, D = roll right)
  Q / E       Yaw   (Q = CCW nose left, E = CW nose right)
  Up / Down   Throttle (starts at hover trim ~0.35)
  K           Inject external roll disturbance (+0.35 N*m for 0.10 s)
  M           Toggle throttle-shift desaturation ON/OFF
  Space       Arm / Disarm
  R           Reset attitude, motors, and PIDs
  Esc         Quit
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import math
import random
import sys
from typing import Callable

from controller import ControlConfig, ControlInput, ControlOutput, FlightController, clampf

GRAVITY_MPS2 = 9.81


@dataclass
class QuadParams:
    """Physical parameters approximated for the V3 4S / 2212-920KV / 9450 airframe."""

    mass_kg: float = 1.35
    arm_length_m: float = 0.225            # Center to motor shaft
    ixx: float = 0.015                     # Roll inertia about +Y_pcb (kg*m^2)
    iyy: float = 0.015                     # Pitch inertia about +X_pcb (kg*m^2)
    izz: float = 0.028                     # Yaw inertia about +Z_pcb (kg*m^2)
    max_thrust_per_motor_n: float = 9.5    # ~0.97 kgf peak thrust per motor on 4S
    yaw_torque_per_thrust: float = 0.022   # N*m per N of thrust
    motor_tau_s: float = 0.035             # 1st-order ESC+motor spool time constant
    ang_damping: float = 0.008             # Aerodynamic rotational damping (N*m/(rad/s))
    gyro_noise_dps: float = 0.4
    angle_noise_deg: float = 0.15
    pwm_hz: float = 250.0                  # Sample-and-hold ESC update rate (compare 50 vs 250)


@dataclass
class QuadState:
    roll_rad: float = 0.0        # About +Y_pcb (right wing down > 0)
    pitch_rad: float = 0.0       # About +X_pcb (nose up > 0)
    yaw_rad: float = 0.0         # About +Z_pcb (CCW nose left > 0)
    roll_rate_rads: float = 0.0
    pitch_rate_rads: float = 0.0
    yaw_rate_rads: float = 0.0
    motor_actual: list[float] | None = None

    def __post_init__(self) -> None:
        if self.motor_actual is None:
            self.motor_actual = [0.0, 0.0, 0.0, 0.0]

    @property
    def roll_deg(self) -> float:
        return math.degrees(self.roll_rad)

    @property
    def pitch_deg(self) -> float:
        return math.degrees(self.pitch_rad)

    @property
    def yaw_deg(self) -> float:
        return math.degrees(self.yaw_rad)

    @property
    def roll_rate_dps(self) -> float:
        return math.degrees(self.roll_rate_rads)

    @property
    def pitch_rate_dps(self) -> float:
        return math.degrees(self.pitch_rate_rads)

    @property
    def yaw_rate_dps(self) -> float:
        return math.degrees(self.yaw_rate_rads)


class QuadSim:
    """1000 Hz physics plant paired with 100 Hz BNO055-rate flight controller."""

    def __init__(
        self,
        params: QuadParams | None = None,
        control_cfg: ControlConfig | None = None,
        seed: int = 42,
    ) -> None:
        self.params = params if params is not None else QuadParams()
        self.controller = FlightController(control_cfg)
        self.state = QuadState()
        self.rng = random.Random(seed)

        self.sim_time_s = 0.0
        self.last_output = ControlOutput()
        self._pwm_cmd = [0.0, 0.0, 0.0, 0.0]
        self._next_pwm_s = 0.0

        self._dist_roll_nm = 0.0
        self._dist_pitch_nm = 0.0
        self._dist_yaw_nm = 0.0
        self._dist_end_s = 0.0

    def hover_throttle(self) -> float:
        return (self.params.mass_kg * GRAVITY_MPS2) / (4.0 * self.params.max_thrust_per_motor_n)

    def reset(self) -> None:
        self.state = QuadState()
        self.controller.reset()
        self.sim_time_s = 0.0
        self.last_output = ControlOutput()
        self._pwm_cmd = [0.0, 0.0, 0.0, 0.0]
        self._next_pwm_s = 0.0
        self._dist_end_s = 0.0

    def inject_disturbance(
        self, roll_nm: float, pitch_nm: float, yaw_nm: float, duration_s: float
    ) -> None:
        self._dist_roll_nm = roll_nm
        self._dist_pitch_nm = pitch_nm
        self._dist_yaw_nm = yaw_nm
        self._dist_end_s = self.sim_time_s + duration_s

    def step_control_cycle(
        self,
        armed: bool,
        rc_roll: float,
        rc_pitch: float,
        rc_yaw: float,
        rc_throttle: float,
        ctrl_dt_s: float = 0.01,
        substeps: int = 10,
        noise: bool = True,
    ) -> ControlOutput:
        """Advance one 100 Hz controller tick (default 10 ms) with 1000 Hz physics."""
        g_noise = (lambda: self.rng.gauss(0.0, self.params.gyro_noise_dps)) if noise else (lambda: 0.0)
        a_noise = (lambda: self.rng.gauss(0.0, self.params.angle_noise_deg)) if noise else (lambda: 0.0)

        inp = ControlInput(
            armed=armed,
            rc_roll=rc_roll,
            rc_pitch=rc_pitch,
            rc_yaw=rc_yaw,
            rc_throttle=rc_throttle,
            roll_deg=self.state.roll_deg + a_noise(),
            pitch_deg=self.state.pitch_deg + a_noise(),
            roll_rate_dps=self.state.roll_rate_dps + g_noise(),
            pitch_rate_dps=self.state.pitch_rate_dps + g_noise(),
            yaw_rate_dps=self.state.yaw_rate_dps + g_noise(),
        )
        out = self.controller.update(inp, ctrl_dt_s)
        self.last_output = out

        sub_dt = ctrl_dt_s / substeps
        arm_xy = self.params.arm_length_m * math.sqrt(0.5)
        pwm_period = (1.0 / self.params.pwm_hz) if self.params.pwm_hz > 0.0 else 0.0

        for _ in range(substeps):
            # Sample-and-hold ESC PWM period models real 50 Hz vs 250 Hz command latency.
            if self.sim_time_s + 1.0e-9 >= self._next_pwm_s:
                self._pwm_cmd = list(out.motor)
                if pwm_period > 0.0:
                    self._next_pwm_s += pwm_period
                    if self._next_pwm_s < self.sim_time_s:
                        self._next_pwm_s = self.sim_time_s + pwm_period

            # 1st-order ESC+motor spool lag.
            alpha = sub_dt / (self.params.motor_tau_s + sub_dt)
            assert self.state.motor_actual is not None
            for i in range(4):
                self.state.motor_actual[i] += alpha * (self._pwm_cmd[i] - self.state.motor_actual[i])

            t = [m * self.params.max_thrust_per_motor_n for m in self.state.motor_actual]
            # Exact cross-product r x F torques for V3 Props-In X-Quad:
            #   M1 (RL, -x,-y, CCW), M2 (FL, -x,+y, CW), M3 (RR, +x,-y, CW), M4 (FR, +x,+y, CCW)
            tau_roll = arm_xy * (t[0] + t[1] - t[2] - t[3])       # +Y: right wing down
            tau_pitch = arm_xy * (t[1] + t[3] - t[0] - t[2])      # +X: nose up
            tau_yaw = self.params.yaw_torque_per_thrust * (       # +Z: CCW nose left
                t[1] + t[2] - t[0] - t[3]
            )

            if self.sim_time_s < self._dist_end_s:
                tau_roll += self._dist_roll_nm
                tau_pitch += self._dist_pitch_nm
                tau_yaw += self._dist_yaw_nm

            tau_roll -= self.params.ang_damping * self.state.roll_rate_rads
            tau_pitch -= self.params.ang_damping * self.state.pitch_rate_rads
            tau_yaw -= self.params.ang_damping * self.state.yaw_rate_rads

            # Simplified decoupled rigid-body Euler integration (accurate for hover/small angles).
            self.state.roll_rate_rads += (tau_roll / self.params.ixx) * sub_dt
            self.state.pitch_rate_rads += (tau_pitch / self.params.iyy) * sub_dt
            self.state.yaw_rate_rads += (tau_yaw / self.params.izz) * sub_dt

            self.state.roll_rad += self.state.roll_rate_rads * sub_dt
            self.state.pitch_rad += self.state.pitch_rate_rads * sub_dt
            self.state.yaw_rad += self.state.yaw_rate_rads * sub_dt
            self.sim_time_s += sub_dt

        return out


@dataclass
class StepMetrics:
    target: float
    final_value: float
    rise_time_s: float
    overshoot_pct: float
    settling_time_s: float
    steady_error: float


def measure_step_response(
    target: float,
    times: list[float],
    values: list[float],
    tol: float,
) -> StepMetrics:
    """Compute rise time (10-90%), overshoot %, settling time, and steady error."""
    t10 = next((t for t, v in zip(times, values) if v >= 0.1 * target), math.nan)
    t90 = next((t for t, v in zip(times, values) if v >= 0.9 * target), math.nan)
    rise = (t90 - t10) if (math.isfinite(t10) and math.isfinite(t90)) else math.nan

    peak = max(values)
    overshoot = max(0.0, (peak - target) / abs(target) * 100.0) if target != 0.0 else 0.0

    settling = math.nan
    for idx in range(len(times)):
        if all(abs(v - target) <= tol for v in values[idx:]):
            settling = times[idx]
            break

    tail_n = max(1, len(values) // 10)
    final_avg = sum(values[-tail_n:]) / tail_n
    return StepMetrics(
        target=target,
        final_value=final_avg,
        rise_time_s=rise,
        overshoot_pct=overshoot,
        settling_time_s=settling,
        steady_error=final_avg - target,
    )


def _run_trace(
    duration_s: float,
    stick_fn: Callable[[float], tuple[float, float, float, float]],
    sim: QuadSim,
    disturb_at: tuple[float, float, float, float, float] | None = None,
    noise: bool = False,
) -> tuple[list[float], list[QuadState], list[ControlOutput]]:
    times: list[float] = []
    states: list[QuadState] = []
    outputs: list[ControlOutput] = []
    steps = int(round(duration_s / 0.01))
    injected = False
    for k in range(steps):
        t = k * 0.01
        if disturb_at is not None and not injected and t >= disturb_at[0]:
            sim.inject_disturbance(disturb_at[1], disturb_at[2], disturb_at[3], disturb_at[4])
            injected = True
        rc_r, rc_p, rc_y, rc_t = stick_fn(t)
        out = sim.step_control_cycle(True, rc_r, rc_p, rc_y, rc_t, ctrl_dt_s=0.01, noise=noise)
        times.append(sim.sim_time_s)
        states.append(
            QuadState(
                roll_rad=sim.state.roll_rad,
                pitch_rad=sim.state.pitch_rad,
                yaw_rad=sim.state.yaw_rad,
                roll_rate_rads=sim.state.roll_rate_rads,
                pitch_rate_rads=sim.state.pitch_rate_rads,
                yaw_rate_rads=sim.state.yaw_rate_rads,
                motor_actual=list(sim.state.motor_actual or [0.0] * 4),
            )
        )
        outputs.append(out)
    return times, states, outputs


def run_headless_benchmark() -> None:
    print("=== TOP/GND FC V3 Control Lab - Headless Simulation Benchmark ===")
    cfg = ControlConfig()
    sim = QuadSim(control_cfg=cfg)
    hover = sim.hover_throttle()
    print(f"Estimated hover throttle (1.35 kg, 4x 9.5 N): {hover:.3f} ({1000 + hover*1000:.0f} us)")
    print(f"Hard 4S thermal ceiling: {cfg.max_throttle:.2f} ({1000 + cfg.max_throttle*1000:.0f} us)\n")

    # 1. Hover trim check
    sim.reset()
    _, st_hover, out_hover = _run_trace(1.5, lambda _t: (0.0, 0.0, 0.0, hover), sim, noise=True)
    max_tilt = max(max(abs(s.roll_deg), abs(s.pitch_deg)) for s in st_hover)
    m_min = min(min(o.motor) for o in out_hover)
    m_max = max(max(o.motor) for o in out_hover)
    print(f"[1] Hover trim (1.5 s, noisy IMU): max tilt = {max_tilt:.2f} deg, motors = [{m_min:.3f}, {m_max:.3f}]")

    # 2. Roll 15 deg step
    sim.reset()
    t, st, out_r = _run_trace(2.0, lambda _t: (15.0 / cfg.max_angle_deg, 0.0, 0.0, hover), sim)
    m_roll = measure_step_response(15.0, t, [s.roll_deg for s in st], tol=1.0)
    print(
        f"[2] Roll  +15 deg step (250 Hz PWM): rise={m_roll.rise_time_s:.2f}s  "
        f"overshoot={m_roll.overshoot_pct:.1f}%  settle(+-1deg)={m_roll.settling_time_s:.2f}s  "
        f"err={m_roll.steady_error:+.2f} deg  motors=[{min(min(o.motor) for o in out_r):.3f},{max(max(o.motor) for o in out_r):.3f}]"
    )

    # 3. Pitch 15 deg step
    sim.reset()
    t, st, _ = _run_trace(2.0, lambda _t: (0.0, 15.0 / cfg.max_angle_deg, 0.0, hover), sim)
    m_pitch = measure_step_response(15.0, t, [s.pitch_deg for s in st], tol=1.0)
    print(
        f"[3] Pitch +15 deg step (250 Hz PWM): rise={m_pitch.rise_time_s:.2f}s  "
        f"overshoot={m_pitch.overshoot_pct:.1f}%  settle(+-1deg)={m_pitch.settling_time_s:.2f}s  "
        f"err={m_pitch.steady_error:+.2f} deg"
    )

    # 4. Yaw 60 deg/s rate step
    sim.reset()
    t, st, _ = _run_trace(2.0, lambda _t: (0.0, 0.0, 60.0 / cfg.max_yaw_rate_dps, hover), sim)
    m_yaw = measure_step_response(60.0, t, [s.yaw_rate_dps for s in st], tol=3.0)
    print(
        f"[4] Yaw   +60 dps step (250 Hz PWM): rise={m_yaw.rise_time_s:.2f}s  "
        f"overshoot={m_yaw.overshoot_pct:.1f}%  settle(+-3dps)={m_yaw.settling_time_s:.2f}s  "
        f"err={m_yaw.steady_error:+.2f} dps"
    )

    # 5. External disturbance kick (+0.35 N*m roll for 0.10 s)
    sim.reset()
    t, st, _ = _run_trace(
        2.5,
        lambda _t: (0.0, 0.0, 0.0, hover),
        sim,
        disturb_at=(0.20, 0.35, 0.0, 0.0, 0.10),
    )
    peak_deg = max(abs(s.roll_deg) for s in st)
    post_t = [ti - 0.30 for ti in t if ti >= 0.30]
    post_v = [s.roll_deg for ti, s in zip(t, st) if ti >= 0.30]
    rec_t = next(
        (post_t[i] for i in range(len(post_t)) if all(abs(v) <= 1.0 for v in post_v[i:])),
        math.nan,
    )
    print(
        f"[5] Disturbance (+0.35 N*m roll, 100 ms): peak={peak_deg:.2f} deg, "
        f"recover(+-1deg)={rec_t:.2f}s, final={st[-1].roll_deg:+.2f} deg"
    )

    # 6. High-throttle saturation: desaturation ON vs OFF
    print("\n[6] High-throttle saturation comparison (throttle=0.68, roll cmd=+15 deg):")
    for desat in (True, False):
        c = ControlConfig(enable_desaturation=desat)
        s_sat = QuadSim(control_cfg=c)
        t_sat, st_sat, out_sat = _run_trace(
            1.5, lambda _t: (15.0 / c.max_angle_deg, 0.0, 0.0, 0.68), s_sat
        )
        ms = measure_step_response(15.0, t_sat, [x.roll_deg for x in st_sat], tol=1.0)
        sat_pct = sum(1 for o in out_sat if o.saturated) / len(out_sat) * 100.0
        print(
            f"    desat={str(desat):5s}: peak={max(x.roll_deg for x in st_sat):.1f} deg  "
            f"overshoot={ms.overshoot_pct:.1f}%  settle={ms.settling_time_s:.2f}s  "
            f"saturated={sat_pct:.0f}%  max_m={max(max(o.motor) for o in out_sat):.3f}"
        )

    # 7. ESC PWM frequency comparison: 50 Hz (current firmware) vs 250 Hz (recommended)
    print("\n[7] ESC PWM latency comparison (Roll +15 deg step):")
    for pwm_hz in (50.0, 250.0):
        p = QuadParams(pwm_hz=pwm_hz)
        s_pwm = QuadSim(params=p)
        t_pwm, st_pwm, _ = _run_trace(2.0, lambda _t: (15.0 / cfg.max_angle_deg, 0.0, 0.0, hover), s_pwm)
        mp = measure_step_response(15.0, t_pwm, [x.roll_deg for x in st_pwm], tol=1.0)
        print(
            f"    PWM {pwm_hz:5.0f} Hz: rise={mp.rise_time_s:.2f}s  "
            f"overshoot={mp.overshoot_pct:.1f}%  settle(+-1deg)={mp.settling_time_s:.2f}s  "
            f"err={mp.steady_error:+.2f} deg"
        )


def run_interactive() -> None:
    import pygame  # Local import so --headless works without a display

    pygame.init()
    screen = pygame.display.set_mode((1100, 680))
    pygame.display.set_caption("TOP/GND FC V3 - Control Lab Simulator")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Consolas", 15)
    font_big = pygame.font.SysFont("Consolas", 20, bold=True)
    font_sm = pygame.font.SysFont("Consolas", 12)

    cfg = ControlConfig()
    sim = QuadSim(control_cfg=cfg)
    armed = True
    rc_throttle = sim.hover_throttle()

    hist_len = 300  # 3 seconds at 100 Hz
    h_roll_sp: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)
    h_roll_act: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)
    h_pitch_sp: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)
    h_pitch_act: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)
    h_yaw_sp: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)
    h_yaw_act: deque[float] = deque([0.0] * hist_len, maxlen=hist_len)

    acc_s = 0.0
    running = True
    while running:
        dt_frame = min(clock.tick(60) / 1000.0, 0.05)

        for ev in pygame.event.get():
            if ev.type == pygame.QUIT:
                running = False
            elif ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_ESCAPE:
                    running = False
                elif ev.key == pygame.K_SPACE:
                    armed = not armed
                    if not armed:
                        sim.controller.reset()
                elif ev.key == pygame.K_r:
                    sim.reset()
                    rc_throttle = sim.hover_throttle()
                    for dq in (h_roll_sp, h_roll_act, h_pitch_sp, h_pitch_act, h_yaw_sp, h_yaw_act):
                        dq.clear()
                        dq.extend([0.0] * hist_len)
                elif ev.key == pygame.K_k:
                    sim.inject_disturbance(0.35, 0.0, 0.0, 0.10)
                elif ev.key == pygame.K_m:
                    cfg.enable_desaturation = not cfg.enable_desaturation
                    sim.controller.set_config(cfg)

        keys = pygame.key.get_pressed()
        rc_roll = (1.0 if keys[pygame.K_d] else 0.0) - (1.0 if keys[pygame.K_a] else 0.0)
        rc_pitch = (1.0 if keys[pygame.K_s] else 0.0) - (1.0 if keys[pygame.K_w] else 0.0)
        rc_yaw = (1.0 if keys[pygame.K_q] else 0.0) - (1.0 if keys[pygame.K_e] else 0.0)
        if keys[pygame.K_UP]:
            rc_throttle = clampf(rc_throttle + 0.35 * dt_frame, 0.0, cfg.max_throttle)
        if keys[pygame.K_DOWN]:
            rc_throttle = clampf(rc_throttle - 0.35 * dt_frame, 0.0, cfg.max_throttle)

        # Fixed 100 Hz controller tick
        acc_s += dt_frame
        while acc_s >= 0.01:
            acc_s -= 0.01
            out = sim.step_control_cycle(armed, rc_roll, rc_pitch, rc_yaw, rc_throttle, 0.01, noise=True)
            h_roll_sp.append(rc_roll * cfg.max_angle_deg)
            h_roll_act.append(sim.state.roll_deg)
            h_pitch_sp.append(rc_pitch * cfg.max_angle_deg)
            h_pitch_act.append(sim.state.pitch_deg)
            h_yaw_sp.append(out.target_yaw_rate_dps)
            h_yaw_act.append(sim.state.yaw_rate_dps)

        # --- Draw UI ---
        screen.fill((18, 22, 29))
        out = sim.last_output

        # Header
        arm_col = (74, 222, 128) if armed else (248, 113, 113)
        screen.blit(font_big.render("FC V3 Control Lab - X-Quad Sim (100 Hz)", True, (226, 232, 240)), (20, 14))
        screen.blit(
            font_big.render(
                f"{'ARMED' if armed else 'DISARMED'}  |  DESAT: {'ON' if cfg.enable_desaturation else 'OFF'}  |  THR: {rc_throttle:.2f}",
                True,
                arm_col,
            ),
            (610, 14),
        )

        # Top-down X-Quad panel
        qx, qy = 220, 265
        pygame.draw.rect(screen, (26, 32, 42), (20, 56, 400, 410), border_radius=10)
        screen.blit(font.render("Top-Down X-Quad (ESP32 = Front / +Y)", True, (148, 163, 184)), (36, 68))

        # Nose arrow
        pygame.draw.polygon(screen, (56, 189, 248), [(qx, qy - 135), (qx - 10, qy - 115), (qx + 10, qy - 115)])
        screen.blit(font_sm.render("FRONT (ESP32)", True, (56, 189, 248)), (qx - 46, qy - 155))

        motors_pos = [
            (qx - 95, qy + 95, "M1 RL CCW"),
            (qx - 95, qy - 95, "M2 FL CW"),
            (qx + 95, qy + 95, "M3 RR CW"),
            (qx + 95, qy - 95, "M4 FR CCW"),
        ]
        for idx, (mx, my, lbl) in enumerate(motors_pos):
            pygame.draw.line(screen, (71, 85, 105), (qx, qy), (mx, my), 6)
            val = out.motor[idx]
            frac = clampf(val / cfg.max_throttle, 0.0, 1.0)
            col = (
                int(60 + 188 * frac),
                int(200 - 110 * max(0.0, frac - 0.6) / 0.4),
                int(240 - 160 * frac),
            )
            r = int(28 + 20 * frac)
            pygame.draw.circle(screen, (38, 46, 58), (mx, my), 46)
            pygame.draw.circle(screen, col, (mx, my), r, 4)
            us = int(round(1000 + val * 1000))
            screen.blit(font_sm.render(lbl, True, (226, 232, 240)), (mx - 36, my - 64))
            screen.blit(font_sm.render(f"{val:.2f} ({us}us)", True, col), (mx - 42, my + 50))

        # Center PCB rectangle
        pygame.draw.rect(screen, (22, 101, 52), (qx - 24, qy - 34, 48, 68), border_radius=4)
        pygame.draw.rect(screen, (148, 163, 184), (qx - 24, qy - 34, 48, 68), 2, border_radius=4)

        # Artificial horizon card (bottom-left)
        hx, hy = 220, 565
        pygame.draw.rect(screen, (26, 32, 42), (20, 480, 400, 175), border_radius=10)
        screen.blit(
            font.render(
                f"Roll: {sim.state.roll_deg:+5.1f} deg   Pitch: {sim.state.pitch_deg:+5.1f} deg",
                True,
                (226, 232, 240),
            ),
            (36, 492),
        )
        screen.blit(
            font.render(
                f"Yaw rate: {sim.state.yaw_rate_dps:+6.1f} dps   Sat: {'YES' if out.saturated else 'NO'}",
                True,
                (251, 191, 36) if out.saturated else (148, 163, 184),
            ),
            (36, 514),
        )
        # Tilted wing line
        ang = -sim.state.roll_rad
        pitch_px = clampf(sim.state.pitch_deg * 1.4, -36.0, 36.0)
        dx, dy = math.cos(ang) * 90.0, math.sin(ang) * 90.0
        pygame.draw.line(screen, (71, 85, 105), (hx - 110, hy), (hx + 110, hy), 2)
        pygame.draw.line(screen, (56, 189, 248), (hx - dx, hy + pitch_px - dy), (hx + dx, hy + pitch_px + dy), 5)
        pygame.draw.circle(screen, (226, 232, 240), (hx, hy), 5)

        # Time-series plots (right column)
        def draw_plot(
            top: int,
            title: str,
            sp: deque[float],
            act: deque[float],
            scale_max: float,
            col_act: tuple[int, int, int],
        ) -> None:
            rect = pygame.Rect(440, top, 640, 170)
            pygame.draw.rect(screen, (26, 32, 42), rect, border_radius=10)
            mid_y = rect.top + 95
            pygame.draw.line(screen, (51, 65, 85), (rect.left + 12, mid_y), (rect.right - 12, mid_y), 1)
            screen.blit(font.render(title, True, (226, 232, 240)), (rect.left + 14, rect.top + 10))
            pts_sp = []
            pts_act = []
            w = rect.width - 24
            for i in range(len(sp)):
                x = rect.left + 12 + (i / (hist_len - 1)) * w
                ys = mid_y - clampf(sp[i] / scale_max, -1.0, 1.0) * 58
                ya = mid_y - clampf(act[i] / scale_max, -1.0, 1.0) * 58
                pts_sp.append((x, ys))
                pts_act.append((x, ya))
            pygame.draw.lines(screen, (148, 163, 184), False, pts_sp, 2)
            pygame.draw.lines(screen, col_act, False, pts_act, 3)

        draw_plot(56, "Roll (deg)   [grey=setpoint, cyan=actual]", h_roll_sp, h_roll_act, 35.0, (56, 189, 248))
        draw_plot(242, "Pitch (deg)  [grey=setpoint, green=actual]", h_pitch_sp, h_pitch_act, 35.0, (74, 222, 128))
        draw_plot(428, "Yaw Rate (dps) [grey=setpoint, amber=actual]", h_yaw_sp, h_yaw_act, 140.0, (251, 191, 36))

        # Help bar
        screen.blit(
            font_sm.render(
                "WASD=Roll/Pitch  Q/E=Yaw  Up/Down=Throttle  K=Kick  M=Desat  Space=Arm  R=Reset  Esc=Quit",
                True,
                (148, 163, 184),
            ),
            (446, 622),
        )

        pygame.display.flip()

    pygame.quit()


def main() -> int:
    parser = argparse.ArgumentParser(description="TOP/GND FC V3 Control Lab Simulator")
    parser.add_argument("--headless", action="store_true", help="Run CLI step/disturbance benchmark")
    args = parser.parse_args()
    if args.headless:
        run_headless_benchmark()
    else:
        run_interactive()
    return 0


if __name__ == "__main__":
    sys.exit(main())
