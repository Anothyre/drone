---
title: "V2 Control Design - TOP/GND Flight Controller V3"
summary: "Coordinate frame, BNO055 P7 axis mapping, Props-In X-Quad mixer, cascaded Angle-P -> Rate-PID architecture, and Stage 3 verification checklist."
date: "2026-12-20"
tags: [control, pid, mixer, bno055, v3, stage3]
---

# V2 Control Design Specification (`TOP/GND Flight Controller V3`)

Hardware-free reference design matching the portable C++17 header [`sim/flight_controller.hpp`](../sim/flight_controller.hpp), its 1-to-1 Python mirror [`sim/controller.py`](../sim/controller.py), and the desktop simulator [`sim/quad_sim.py`](../sim/quad_sim.py).

## 1. Sensor Fusion Decision

> [!IMPORTANT]
> **Use BNO055 internal `IMU` fusion mode (`0x08`, 100 Hz, Accel + Gyro, no magnetometer) for Roll and Pitch. Do NOT build a custom attitude Kalman filter for V3.**

- **Outer loop (Roll / Pitch angle):** Euler angles derived from BNO055 unit quaternion (`sensors.cpp` already computes this at 100 Hz).
- **Inner loop (Roll / Pitch / Yaw rate):** Raw BNO055 gyroscope rates (`deg/s`) with zero fusion lag.
- **Yaw:** Direct **Rate mode** (`rc_yaw -> target_yaw_rate_dps`). Heading hold is omitted, so slow yaw drift without a magnetometer does not affect hover stability.
- **Future Kalman scope:** Only add a complementary/Kalman filter later for **altitude hold (`ALT_HOLD`)** combining `DPS368` barometer + vertical acceleration.

---

## 2. Verified V3 PCB Frame & Motor Layout

Verified from `KiCAD/Drone_Flight_Controller/Drone_Flight_Controller.kicad_pcb`, `firmware/include/board_v3.h` (BNO055 B.Cu preset `P7`: `AXIS_MAP_CONFIG = 0x24`, `AXIS_MAP_SIGN = 0x05`), and `firmware/tools/imu_viewer/index.html`.

Looking down at the **top side (`F.Cu`)** with `U6` (`ESP32-S3-MINI-1`) pointing **FORWARD**:

```text
                    FRONT / NOSE (+Y_pcb, U6 ESP32-S3)
                                  ^
        M2 (GPIO2, FL, CW)        |        M4 (GPIO4, FR, CCW)
           (x=-19.5, y=-24.5)  \  |  /  (x=+19.5, y=-24.5)
               CW  ↻            \ | /            ↺  CCW
                                [PCB]
           USB-C (-X_pcb)  -----+---+-----> +X_pcb (RIGHT)
                                / | \
               CCW ↺           /  |  \           ↻  CW
           (x=-19.5, y=+19.5)     |     (x=+19.5, y=+19.4)
        M1 (GPIO1, RL, CCW)       |        M3 (GPIO3, RR, CW)
                                  v
                     REAR / TAIL (-Y_pcb, J1 XT60)
```

*(Note: KiCad's Y-axis points down on screen, so `U6` at KiCad `y = -24.6 mm` is physical **+Y_pcb (Forward)**, and `J1` XT60 at KiCad `y = +26.5 mm` is physical **-Y_pcb (Rear)**.)*

- **`+X_pcb`** = Right (`M3`, `M4`; `USB-C` is on `-X_pcb`)
- **`+Y_pcb`** = Forward / Nose (`U6` ESP32-S3)
- **`+Z_pcb`** = Up (out of `F.Cu` toward sky)

Right-hand rule body rotations:
- **Pitch (`+θ`):** Nose UP (thumb along `+X_pcb` right)
- **Roll (`+φ`):** Right wing DOWN (thumb along `+Y_pcb` forward)
- **Yaw (`+ψ`):** Nose LEFT / CCW from above (thumb along `+Z_pcb` up)

---

## 3. Critical `sensors.cpp` Axis-Swap Trap

> [!WARNING]
> In `firmware/src/sensors.cpp`, `quatToEulerDeg` assigns rotation about **`+X_pcb`** to `imu.roll_deg` and rotation about **`+Y_pcb`** to `imu.pitch_deg`. Because the V3 PCB flies with **`+Y_pcb` (ESP32)** facing forward, **X and Y must be swapped** before entering the controller.

Use `v2_control::makeInputFromV3Imu(...)` (or the table below):

| Physical Body Quantity | Positive Meaning (RHR) | `sensors.cpp` Field | Sign |
|---|---|---|---|
| `pitch_deg` | Nose UP | `imu.roll_deg` (about `+X_pcb`) | `+` |
| `pitch_rate_dps` | Pitching Nose UP | `imu.gyro_x_dps` (about `+X_pcb`) | `+` |
| `roll_deg` | Right wing DOWN | `imu.pitch_deg` (about `+Y_pcb`) | `+` |
| `roll_rate_dps` | Rolling Right wing DOWN | `imu.gyro_y_dps` (about `+Y_pcb`) | `+` |
| `yaw_rate_dps` | Nose LEFT (CCW from above) | `imu.gyro_z_dps` (about `+Z_pcb`) | `+` |

Failing to perform this swap causes Pitch corrections to drive Roll motors and immediately flips the quadcopter on takeoff.

---

## 4. Cascaded Control Architecture

```mermaid
flowchart LR
    RC["RC Sticks\n(roll, pitch, yaw, throttle)"] --> ANG["Outer Loop: Angle P\n(max ±25 deg, Kp=4.5)"]
    IMU_ANG["BNO055 Euler\n(roll_deg, pitch_deg)"] --> ANG
    ANG -->|"target rate (deg/s)\n(±180 dps)"| RATE["Inner Loop: Rate PID\n(D-on-meas, LPF, anti-windup)"]
    RC -->|"yaw rate\n(±120 dps)"| RATE
    IMU_GYR["BNO055 Gyro\n(deg/s)"] --> RATE
    RATE -->|"u_roll, u_pitch, u_yaw"| MIX["Props-In X-Quad Mixer\n+ Throttle-Shift Desat"]
    RC -->|"throttle [0..0.72]"| MIX
    MIX -->|"m1..m4 [0.08..0.72]"| ESC["MotorBank::setThrottle\n(1000..2000 us PWM)"]
```

### Key Safeguards vs. V1 (`control_task.cpp`)
1. **Symmetric bipolar PID limits:** Rate PIDs output `[-out_limit, +out_limit]`, fixing V1's `[0.0, 1.0]` one-way bug.
2. **Clean disarm & low-throttle reset:** When `!armed` or `rc_throttle < 0.05`, motors output `0.0` and all PID states (`integral_`, `prev_measurement_`, `d_filtered_`, `has_prev_`) clear completely.
3. **Derivative-on-measurement + `dt`-invariant LPF:** `raw_d = -(measurement - prev_measurement) / dt`, filtered with `alpha = dt / (RC + dt)` where `RC = 1 / (2π * d_cutoff_hz)`. No D-kick on sudden stick steps, and cutoff frequency stays valid even if loop timing jitters.
4. **Conditional anti-windup:** Integrator pauses only when total output is saturated *and* `error` pushes further into saturation; reversing error immediately unwinds it.
5. **`dt` guards:** `dt <= 1e-5` or non-finite inputs return `0.0`; `dt` is clamped to `<= 0.05 s` so stalls cannot blow up the integrator.
6. **Hard 4S thermal ceiling:** `max_throttle = 0.72f` (matches `MotorBank::FLIGHT_MAX_THROTTLE` for `2212 / 920KV` + `9450` props on 4S).

---

## 5. Props-In X-Quad Mixing Matrix

Derived directly from cross-product torques `τ = r × F` and Newton's 3rd law (a CW prop exerts a CCW `+Z` reaction torque on the frame; a CCW prop exerts a CW `-Z` torque):

| Motor | GPIO | Corner | Prop Spin (top view) | Throttle (`T`) | Pitch (`P`, nose up) | Roll (`R`, right down) | Yaw (`Y`, CCW nose left) |
|---|---:|---|---|---:|---:|---:|---:|
| **M1** | `GPIO1` | Rear-Left | **CCW** | `+1` | `-1` | `+1` | `-1` |
| **M2** | `GPIO2` | Front-Left | **CW** | `+1` | `+1` | `+1` | `+1` |
| **M3** | `GPIO3` | Rear-Right | **CW** | `+1` | `-1` | `-1` | `+1` |
| **M4** | `GPIO4` | Front-Right | **CCW** | `+1` | `+1` | `-1` | `-1` |

```text
raw[0] = T - u_pitch + u_roll - u_yaw   // M1: RL CCW
raw[1] = T + u_pitch + u_roll + u_yaw   // M2: FL CW
raw[2] = T - u_pitch - u_roll + u_yaw   // M3: RR CW
raw[3] = T + u_pitch - u_roll - u_yaw   // M4: FR CCW
```

**Orthogonality check:** Every pair of columns `{T, P, R, Y}` has dot product `0`, and each column has squared norm `4`. Control axes are completely decoupled in the linear region.

### Throttle-Shift Desaturation (`enable_desaturation = true`)

Naive per-motor clamping destroys stabilizing torque differences near full or idle throttle. Shifting all 4 motors together preserves the differences:

```text
min_m = min(raw[0..3])
max_m = max(raw[0..3])
if max_m > max_throttle:
    raw[i] -= (max_m - max_throttle)
else if min_m < idle_spin_throttle:
    raw[i] += (idle_spin_throttle - min_m)
motor[i] = clamp(raw[i], idle_spin_throttle, max_throttle)
```

---

## 6. Default Starting Gains (Verified in `sim/quad_sim.py`)

| Parameter | Default | Unit | Notes |
|---|---:|---|---|
| `max_angle_deg` | `25.0` | `deg` | Gentle beginner angle cap |
| `kp_angle_roll` / `kp_angle_pitch` | `4.5` | `dps/deg` | 10 deg error -> 45 dps target rate |
| `max_rate_dps` / `max_yaw_rate_dps` | `180.0` / `120.0` | `deg/s` | Inner-loop rate ceilings |
| `roll_rate` / `pitch_rate` | `Kp=0.0010, Ki=0.0006, Kd=0.000045` | `1/dps` | `d_cutoff=20 Hz`, `i_limit=0.12`, `out_limit=0.30` |
| `yaw_rate` | `Kp=0.0030, Ki=0.0015, Kd=0.0` | `1/dps` | `d_cutoff=15 Hz`, `i_limit=0.10`, `out_limit=0.25` |
| `min_active_throttle` / `idle_spin_throttle` | `0.05` / `0.08` | norm | Reset below `0.05`; active spin floor `0.08` |
| `max_throttle` | `0.72` | norm | 4S / 9450 thermal limit |

Headless 100 Hz simulation benchmark (`python sim/quad_sim.py --headless`):
- **Hover trim (noisy IMU):** max tilt `0.08 deg`, estimated hover throttle `~0.35` (`1349 µs`)
- **Roll / Pitch +15° step:** rise `0.31 s`, overshoot `1.5%`, settle (±1°) `0.42 s`, error `-0.03 deg`
- **Yaw +60°/s step:** rise `0.31 s`, overshoot `2.9%`, settle (±3°/s) `0.42 s`, error `+1.15 dps`
- **Disturbance (+0.35 N·m roll, 100 ms):** peak `4.29 deg`, recover (±1°) `0.30 s`

---

## 7. Firmware Integration Notes (Out of Scope for Control Lab)

1. **Drop-in header:** Copy `sim/flight_controller.hpp` into `firmware/include/` once Stage 3 begins.
2. **Bump ESC PWM frequency before first flight:** `firmware/include/motors.h` currently uses `PWM_FREQ_HZ = 50` (20 ms period). While gentle hover gains tolerate it in simulation, **bump to `250-400 Hz`** for real hardware to remove unnecessary phase lag during fast gusts and higher PID gains (verify ESCs accept 250-400 Hz on the bench with props off first).
3. **Loop pacing:** Call `FlightController::update()` at a deterministic `100 Hz` (`10 ms`) synced with BNO055 reads using `vTaskDelayUntil` or a fixed `micros()` schedule, passing actual measured `dt_s`.

---

## 8. Stage 3 Verification & First-Hover Checklist

### A. Props-Off Handheld Sign Check (Mandatory Before Every First Flight)
- [ ] Arm at ~`0.20` throttle with **props OFF** and verify spin direction of every corner matches Section 2 (`M1 CCW`, `M2 CW`, `M3 CW`, `M4 CCW`).
- [ ] **Pitch nose down:** front motors (`M2`, `M4`) must speed up; rear motors (`M1`, `M3`) slow down.
- [ ] **Roll right wing down:** right motors (`M3`, `M4`) must speed up; left motors (`M1`, `M2`) slow down.
- [ ] **Twist nose left (CCW from above):** CCW motors (`M1`, `M4`) must speed up to fight the twist.
- [ ] **Disarm / link loss:** all 4 motors drop immediately to `1000 µs`, PID integrals clear.

### B. First-Hover Tuning Sequence (Props On, Open Space, Tethered or Safe Floor)
1. Start with `Ki = 0` on Roll/Pitch and conservative `Kp` (`~0.0008`). Verify gentle hover stability.
2. Raise `Kp` until quick oscillations appear, then back off ~25%.
3. Raise `Kd` in small steps (`0.00001`) to damp overshoot; stop immediately if motors get warm or buzz audibly.
4. Re-enable small `Ki` (`0.0004 - 0.0008`) to trim out CG/battery offset.
5. Repeat lightly on Yaw (`Kp`, `Ki`, keep `Kd = 0`).
6. Keep `max_throttle = 0.72` enforced at all times on 4S with `9450` props.

---

## 9. Running the Control Lab Locally

```powershell
# Unit & closed-loop tests
python -m pytest -v sim/test_control.py

# Headless step / disturbance / desaturation / PWM benchmark
python sim/quad_sim.py --headless

# Interactive pygame simulator (WASD, Q/E, Up/Down, K=Kick, M=Desat, Space=Arm, R=Reset)
python sim/quad_sim.py
```
