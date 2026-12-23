"""Unit and closed-loop verification tests for the V2 Control Lab.

Run with:
  python -m pytest -v sim/test_control.py
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

SIM_DIR = Path(__file__).resolve().parent
if str(SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM_DIR))

from controller import (
    ControlConfig,
    ControlInput,
    FlightController,
    PidConfig,
    PidController,
    make_input_from_v3_imu,
)
from quad_sim import QuadSim, _run_trace, measure_step_response


def test_disarmed_outputs_zero_and_resets_pid_state() -> None:
    fc = FlightController()
    # Build up non-zero integral and derivative memory while armed and tilted.
    out_armed = fc.update(
        ControlInput(
            armed=True,
            rc_throttle=0.40,
            roll_deg=10.0,
            roll_rate_dps=30.0,
        ),
        dt_s=0.01,
    )
    assert any(m > 0.0 for m in out_armed.motor)
    assert fc.roll_pid.integral != 0.0 or fc.roll_pid.has_prev

    # Disarm must immediately command strict zeros and clear all PID memory.
    out_disarmed = fc.update(
        ControlInput(
            armed=False,
            rc_throttle=0.50,
            roll_deg=15.0,
            roll_rate_dps=50.0,
        ),
        dt_s=0.01,
    )
    assert out_disarmed.motor == [0.0, 0.0, 0.0, 0.0]
    assert fc.roll_pid.integral == 0.0
    assert fc.roll_pid.d_filtered == 0.0
    assert not fc.roll_pid.has_prev

    # Re-arming at neutral must not produce a stale I or D spike.
    out_rearm = fc.update(
        ControlInput(armed=True, rc_throttle=0.35),
        dt_s=0.01,
    )
    assert out_rearm.u_roll == pytest.approx(0.0)
    assert out_rearm.u_pitch == pytest.approx(0.0)
    assert out_rearm.u_yaw == pytest.approx(0.0)
    assert all(m == pytest.approx(0.35) for m in out_rearm.motor)


def test_handheld_physical_sign_checks_all_axes() -> None:
    fc = FlightController()

    # 1. Pitch nose down (pitch_deg < 0) -> must boost FRONT motors (M2, M4) to lift nose up.
    out_pitch = fc.update(
        ControlInput(armed=True, rc_throttle=0.35, pitch_deg=-10.0),
        dt_s=0.01,
    )
    front_avg = 0.5 * (out_pitch.motor[1] + out_pitch.motor[3])  # M2 FL, M4 FR
    rear_avg = 0.5 * (out_pitch.motor[0] + out_pitch.motor[2])   # M1 RL, M3 RR
    assert out_pitch.u_pitch > 0.0
    assert front_avg > rear_avg

    fc.reset()
    # 2. Roll right wing down (roll_deg > 0) -> must boost RIGHT motors (M3, M4) to lift right wing.
    out_roll = fc.update(
        ControlInput(armed=True, rc_throttle=0.35, roll_deg=10.0),
        dt_s=0.01,
    )
    right_avg = 0.5 * (out_roll.motor[2] + out_roll.motor[3])    # M3 RR, M4 FR
    left_avg = 0.5 * (out_roll.motor[0] + out_roll.motor[1])     # M1 RL, M2 FL
    assert out_roll.u_roll < 0.0
    assert right_avg > left_avg

    fc.reset()
    # 3a. Commanded positive yaw rate (+Z, CCW nose left) -> Newton's 3rd law:
    #     must boost CW props (M2 FL, M3 RR) to push the frame CCW.
    out_yaw_cmd = fc.update(
        ControlInput(armed=True, rc_throttle=0.35, rc_yaw=0.5),
        dt_s=0.01,
    )
    cw_avg = 0.5 * (out_yaw_cmd.motor[1] + out_yaw_cmd.motor[2])    # M2, M3 CW
    ccw_avg = 0.5 * (out_yaw_cmd.motor[0] + out_yaw_cmd.motor[3])   # M1, M4 CCW
    assert out_yaw_cmd.u_yaw > 0.0
    assert cw_avg > ccw_avg

    fc.reset()
    # 3b. Physical CCW disturbance (yaw_rate_dps > 0, stick centered) ->
    #     must boost CCW props (M1 RL, M4 FR) to apply CW restoring torque.
    out_yaw_dist = fc.update(
        ControlInput(armed=True, rc_throttle=0.35, yaw_rate_dps=40.0),
        dt_s=0.01,
    )
    cw_avg_d = 0.5 * (out_yaw_dist.motor[1] + out_yaw_dist.motor[2])
    ccw_avg_d = 0.5 * (out_yaw_dist.motor[0] + out_yaw_dist.motor[3])
    assert out_yaw_dist.u_yaw < 0.0
    assert ccw_avg_d > cw_avg_d


def test_rate_pid_is_symmetric_bipolar() -> None:
    pid = PidController(PidConfig(kp=0.01, ki=0.0, kd=0.0, out_limit=0.30))
    pos = pid.step(setpoint=20.0, measurement=0.0, dt_s=0.01)
    pid.reset()
    neg = pid.step(setpoint=-20.0, measurement=0.0, dt_s=0.01)
    assert pos == pytest.approx(0.20)
    assert neg == pytest.approx(-0.20)


def test_derivative_on_measurement_has_no_setpoint_kick() -> None:
    pid = PidController(PidConfig(kp=0.0, ki=0.0, kd=1.0, d_cutoff_hz=0.0, out_limit=10.0))
    # Seed previous measurement = 5.0
    assert pid.step(setpoint=0.0, measurement=5.0, dt_s=0.01) == pytest.approx(0.0)
    # Huge step in setpoint while measurement stays constant -> D-term must be exactly 0.
    out = pid.step(setpoint=100.0, measurement=5.0, dt_s=0.01)
    assert out == pytest.approx(0.0)
    # Rising measurement (+10 over 0.01 s -> +1000/s) -> opposing negative D-term (-1000, clamped -10).
    out_meas = pid.step(setpoint=100.0, measurement=15.0, dt_s=0.01)
    assert out_meas < 0.0


def test_anti_windup_freezes_in_saturation_and_unwinds() -> None:
    pid = PidController(PidConfig(kp=1.0, ki=2.0, kd=0.0, i_limit=10.0, out_limit=0.5))
    # Drive hard into positive saturation with positive error: integral must not grow.
    for _ in range(50):
        out = pid.step(setpoint=10.0, measurement=0.0, dt_s=0.01, allow_i=True)
        assert out == pytest.approx(0.5)
    assert pid.integral == pytest.approx(0.0)

    # Now build a small legitimate integral within output limits.
    pid.reset()
    for _ in range(5):
        pid.step(setpoint=0.1, measurement=0.0, dt_s=0.01, allow_i=True)
    i_before = pid.integral
    assert i_before > 0.0

    # Push into positive saturation again -> must stay frozen.
    pid.step(setpoint=10.0, measurement=0.0, dt_s=0.01, allow_i=True)
    assert pid.integral == pytest.approx(i_before)

    # Moderate reversal exits positive saturation and unwinds the integral.
    pid.step(setpoint=-0.2, measurement=0.0, dt_s=0.01, allow_i=True)
    assert pid.integral < i_before

    # Even while STILL saturated high, a negative error must be allowed to unwind I.
    pid_hi = PidController(PidConfig(kp=0.1, ki=2.0, kd=0.0, i_limit=1.0, out_limit=0.5))
    pid_hi.integral = 0.30  # ki * integral = 0.60 > out_limit (0.50)
    out_hi = pid_hi.step(setpoint=-0.1, measurement=0.0, dt_s=0.01, allow_i=True)
    assert out_hi == pytest.approx(0.5)
    assert pid_hi.integral < 0.30


def test_dt_safety_guards() -> None:
    pid = PidController(PidConfig(kp=0.5, ki=1.0, kd=0.01, out_limit=1.0))
    for bad_dt in (0.0, -0.01, math.nan, math.inf):
        val = pid.step(setpoint=10.0, measurement=0.0, dt_s=bad_dt)
        assert val == 0.0
        assert math.isfinite(val)

    # Very large dt must be clamped to 50 ms so I cannot explode.
    pid.reset()
    pid.step(setpoint=0.2, measurement=0.0, dt_s=5.0)
    assert pid.integral == pytest.approx(0.2 * 0.05)


def test_hard_4s_throttle_ceiling() -> None:
    fc = FlightController()
    out = fc.update(
        ControlInput(
            armed=True,
            rc_throttle=1.0,
            rc_roll=1.0,
            rc_pitch=1.0,
            rc_yaw=1.0,
            roll_deg=-25.0,
            pitch_deg=-25.0,
            roll_rate_dps=-100.0,
            pitch_rate_dps=-100.0,
            yaw_rate_dps=-100.0,
        ),
        dt_s=0.01,
    )
    assert all(0.0 <= m <= 0.72 for m in out.motor)


def test_desaturation_preserves_differential_torque_near_ceiling() -> None:
    # Construct inputs where throttle=0.70 and u_roll=0.10 exactly (kp_angle=0, direct rate P).
    def make_fc(desat: bool) -> FlightController:
        cfg = ControlConfig(
            max_angle_deg=25.0,
            kp_angle_roll=1.0,
            kp_angle_pitch=0.0,
            max_rate_dps=200.0,
            roll_rate=PidConfig(kp=0.01, ki=0.0, kd=0.0, out_limit=0.30),
            pitch_rate=PidConfig(kp=0.0, ki=0.0, kd=0.0, out_limit=0.30),
            yaw_rate=PidConfig(kp=0.0, ki=0.0, kd=0.0, out_limit=0.25),
            max_throttle=0.72,
            idle_spin_throttle=0.08,
            enable_desaturation=desat,
        )
        return FlightController(cfg)

    inp = ControlInput(armed=True, rc_throttle=0.70, roll_deg=-10.0)  # target rate +10 -> u_roll +0.10
    out_desat = make_fc(True).update(inp, dt_s=0.01)
    out_naive = make_fc(False).update(inp, dt_s=0.01)

    assert out_desat.saturated and out_naive.saturated
    assert out_desat.u_roll == pytest.approx(0.10)

    # Full differential (left - right) = 2 * u_roll = 0.20 must survive with desaturation.
    diff_desat = out_desat.motor[0] - out_desat.motor[2]
    diff_naive = out_naive.motor[0] - out_naive.motor[2]
    assert diff_desat == pytest.approx(0.20)
    assert diff_naive == pytest.approx(0.12)  # crushed from 0.20 down to 0.72 - 0.60


def test_closed_loop_stability_100hz() -> None:
    cfg = ControlConfig()
    sim = QuadSim(control_cfg=cfg)
    hover = sim.hover_throttle()

    # Roll +15 deg step
    sim.reset()
    t, st, _ = _run_trace(2.0, lambda _t: (15.0 / cfg.max_angle_deg, 0.0, 0.0, hover), sim)
    m_roll = measure_step_response(15.0, t, [s.roll_deg for s in st], tol=1.0)
    assert m_roll.settling_time_s < 1.0
    assert m_roll.overshoot_pct < 20.0
    assert abs(m_roll.steady_error) < 0.5

    # Pitch +15 deg step
    sim.reset()
    t, st, _ = _run_trace(2.0, lambda _t: (0.0, 15.0 / cfg.max_angle_deg, 0.0, hover), sim)
    m_pitch = measure_step_response(15.0, t, [s.pitch_deg for s in st], tol=1.0)
    assert m_pitch.settling_time_s < 1.0
    assert m_pitch.overshoot_pct < 20.0
    assert abs(m_pitch.steady_error) < 0.5

    # Yaw +60 dps step
    sim.reset()
    t, st, _ = _run_trace(2.0, lambda _t: (0.0, 0.0, 60.0 / cfg.max_yaw_rate_dps, hover), sim)
    m_yaw = measure_step_response(60.0, t, [s.yaw_rate_dps for s in st], tol=3.0)
    assert m_yaw.settling_time_s < 1.0

    # Disturbance recovery
    sim.reset()
    t, st, _ = _run_trace(
        2.0,
        lambda _t: (0.0, 0.0, 0.0, hover),
        sim,
        disturb_at=(0.20, 0.35, 0.0, 0.0, 0.10),
    )
    assert abs(st[-1].roll_deg) < 1.0


def test_v3_imu_frame_helper_swaps_xy() -> None:
    inp = make_input_from_v3_imu(
        armed=True,
        rc_roll=0.1,
        rc_pitch=0.2,
        rc_yaw=0.3,
        rc_throttle=0.4,
        imu_roll_deg=11.0,    # Rotation about +X_pcb -> body pitch
        imu_pitch_deg=22.0,   # Rotation about +Y_pcb -> body roll
        imu_gx_dps=33.0,      # Rate about +X_pcb -> body pitch rate
        imu_gy_dps=44.0,      # Rate about +Y_pcb -> body roll rate
        imu_gz_dps=55.0,      # Rate about +Z_pcb -> body yaw rate
    )
    assert inp.pitch_deg == pytest.approx(11.0)
    assert inp.roll_deg == pytest.approx(22.0)
    assert inp.pitch_rate_dps == pytest.approx(33.0)
    assert inp.roll_rate_dps == pytest.approx(44.0)
    assert inp.yaw_rate_dps == pytest.approx(55.0)
