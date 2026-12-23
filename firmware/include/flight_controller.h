#pragma once

// Portable, hardware-free cascaded flight controller for TOP/GND FC V3.
// Based on sim/flight_controller.hpp (100 Hz BNO055 IMU mode + direct gyro rates).
// Configured for Felix's verified F450 test frame (Front = white arms / XT60, Props-Out):
//   M1 (GPIO1): Front-Right (FR), CW   (hole / black cap -> +Z CCW reaction torque)
//   M2 (GPIO2): Rear-Right  (RR), CCW  (no hole / white cap -> -Z CW reaction torque)
//   M3 (GPIO3): Front-Left  (FL), CCW  (no hole / white cap -> -Z CW reaction torque)
//   M4 (GPIO4): Rear-Left   (RL), CW   (hole / black cap -> +Z CCW reaction torque)

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace v2_control {

constexpr float kPi = 3.14159265358979323846f;

inline float clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

// Gains and limits for a single-axis PID loop.
struct PidConfig {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float d_cutoff_hz = 20.0f;  // 1st-order low-pass cutoff on the D-term
    float i_limit = 0.12f;      // Symmetric cap on |I-term| contribution
    float out_limit = 0.30f;    // Symmetric output limit [-out_limit, +out_limit]

    PidConfig() = default;
    PidConfig(float p, float i, float d, float cutoff_hz, float i_lim, float out_lim)
        : kp(p), ki(i), kd(d), d_cutoff_hz(cutoff_hz), i_limit(i_lim), out_limit(out_lim) {}
};

// Reusable PID controller with:
//   - derivative-on-measurement (avoids D-kick on sudden stick changes)
//   - dt-invariant 1st-order low-pass filter on the D-term
//   - conditional anti-windup (freezes I when saturated in the same direction)
//   - safe dt guards and clean reset on disarm
class PidController {
public:
    explicit PidController(const PidConfig &cfg = PidConfig{}) : cfg_(cfg) {}

    void setConfig(const PidConfig &cfg) { cfg_ = cfg; }
    const PidConfig &config() const { return cfg_; }

    void reset() {
        integral_ = 0.0f;
        prev_measurement_ = 0.0f;
        d_filtered_ = 0.0f;
        has_prev_ = false;
    }

    float step(float setpoint, float measurement, float dt_s, bool allow_i = true) {
        if (!std::isfinite(setpoint) || !std::isfinite(measurement) || !std::isfinite(dt_s)) {
            return 0.0f;
        }
        if (dt_s <= 1.0e-5f) {
            return 0.0f;
        }
        constexpr float kMaxDtS = 0.05f;  // 50 ms cap prevents huge I jumps after pauses
        if (dt_s > kMaxDtS) {
            dt_s = kMaxDtS;
        }

        const float error = setpoint - measurement;
        const float p_term = cfg_.kp * error;

        // Derivative-on-measurement: minus sign opposes rapid changes in the measured rate.
        float d_term = 0.0f;
        if (has_prev_) {
            const float raw_d = -(measurement - prev_measurement_) / dt_s;
            if (cfg_.d_cutoff_hz > 0.0f) {
                const float rc = 1.0f / (2.0f * kPi * cfg_.d_cutoff_hz);
                const float alpha = dt_s / (rc + dt_s);
                d_filtered_ += alpha * (raw_d - d_filtered_);
            } else {
                d_filtered_ = raw_d;
            }
            d_term = cfg_.kd * d_filtered_;
        } else {
            d_filtered_ = 0.0f;
            has_prev_ = true;
        }
        prev_measurement_ = measurement;

        // Candidate integral with conditional anti-windup.
        float candidate_i = integral_;
        if (allow_i && cfg_.ki > 0.0f) {
            const float current_total = p_term + (cfg_.ki * integral_) + d_term;
            const bool sat_high = (current_total >= cfg_.out_limit) && (error > 0.0f);
            const bool sat_low = (current_total <= -cfg_.out_limit) && (error < 0.0f);
            if (!sat_high && !sat_low) {
                const float max_integral_state = cfg_.i_limit / cfg_.ki;
                candidate_i = clampf(integral_ + error * dt_s, -max_integral_state, max_integral_state);
            }
        }
        integral_ = candidate_i;

        const float i_term = cfg_.ki * integral_;
        const float output = p_term + i_term + d_term;
        return clampf(output, -cfg_.out_limit, cfg_.out_limit);
    }

    float integralState() const { return integral_; }
    float filteredDerivative() const { return d_filtered_; }

private:
    PidConfig cfg_;
    float integral_ = 0.0f;
    float prev_measurement_ = 0.0f;
    float d_filtered_ = 0.0f;
    bool has_prev_ = false;
};

// Complete configuration for the cascaded Angle-P -> Rate-PID -> Props-Out X-Quad mixer.
struct ControlConfig {
    // Outer loop: stick angle limits and P-gains (output: target rate in deg/s per deg error).
    float max_angle_deg = 25.0f;
    float kp_angle_roll = 4.2f;
    float kp_angle_pitch = 4.2f;

    // Rate ceilings (deg/s) for inner loop setpoints.
    float max_rate_dps = 180.0f;
    float max_yaw_rate_dps = 120.0f;

    // Inner loop: rate PIDs (input: deg/s, output: normalized mixer command).
    // Tuned on V3 F450 bench sweeps (2026-12-24 Round 2: HP RMS <0.10 deg, 2.3 dps gyro RMS).
    PidConfig roll_rate{0.0014f, 0.0004f, 0.000050f, 12.0f, 0.12f, 0.30f};
    PidConfig pitch_rate{0.0014f, 0.0004f, 0.000050f, 12.0f, 0.12f, 0.30f};
    PidConfig yaw_rate{0.0035f, 0.0012f, 0.0f, 15.0f, 0.10f, 0.25f};

    // Throttle boundaries and safety caps (4S + 9450 props).
    float min_active_throttle = 0.04f;  // Below this: motors 0.0 and PIDs stay reset
    float idle_spin_throttle = 0.05f;   // 1050 us floor, above measured 1035 us spin-up
    float max_throttle = 0.72f;         // Matches MotorBank::FLIGHT_MAX_THROTTLE

    // Shift all 4 motors together on saturation to preserve stabilizing torque differences.
    bool enable_desaturation = true;
};

// Controller input in the RIGHT-HANDED BODY FRAME (white arms / XT60 facing FORWARD):
//   roll_deg / roll_rate_dps   : Right wing DOWN > 0
//   pitch_deg / pitch_rate_dps : Nose UP > 0
//   yaw_rate_dps               : Nose LEFT / CCW from above > 0
struct ControlInput {
    bool armed = false;
    float rc_roll = 0.0f;       // [-1, +1]: +1 commands right wing down
    float rc_pitch = 0.0f;      // [-1, +1]: +1 commands nose up
    float rc_yaw = 0.0f;        // [-1, +1]: +1 commands nose left (CCW from above)
    float rc_throttle = 0.0f;   // [0, 1]

    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float roll_rate_dps = 0.0f;
    float pitch_rate_dps = 0.0f;
    float yaw_rate_dps = 0.0f;
};

// Normalized motor throttles matching MotorBank::setThrottle(m1, m2, m3, m4).
struct ControlOutput {
    float motor[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // [M1=FR, M2=RR, M3=FL, M4=RL]
    float target_roll_rate_dps = 0.0f;
    float target_pitch_rate_dps = 0.0f;
    float target_yaw_rate_dps = 0.0f;
    float u_roll = 0.0f;
    float u_pitch = 0.0f;
    float u_yaw = 0.0f;
    bool saturated = false;
};

// Maps BNO055 P7 PCB readings and groundstation/boden.py sticks into Felix's F450 body frame.
// Verified against Dec 8 forward-tilt CSV (nose down -> imu.roll_deg = +27.7 deg):
//   body pitch (nose up > 0)        = -imu.roll_deg,  rate = -imu.gyro_x_dps
//   body roll  (right wing down >0) = -imu.pitch_deg, rate = -imu.gyro_y_dps
//   body yaw   (CCW nose left > 0)  = +imu.yaw_deg,   rate = +imu.gyro_z_dps
// Pilot sticks (boden.py):
//   rc_roll  = +rc.roll  (right stick / D -> right wing down)
//   rc_pitch = -rc.pitch (forward stick / W -> nose down)
//   rc_yaw   = -rc.yaw   (right yaw stick -> nose right / CW)
inline ControlInput makeInputFromFelixFrame(bool armed,
                                            float rc_roll,
                                            float rc_pitch,
                                            float rc_yaw,
                                            float rc_throttle,
                                            float imu_roll_deg,
                                            float imu_pitch_deg,
                                            float imu_gx_dps,
                                            float imu_gy_dps,
                                            float imu_gz_dps) {
    ControlInput in{};
    in.armed = armed;
    in.rc_roll = rc_roll;
    in.rc_pitch = -rc_pitch;
    in.rc_yaw = -rc_yaw;
    in.rc_throttle = rc_throttle;
    in.pitch_deg = -imu_roll_deg;
    in.roll_deg = -imu_pitch_deg;
    in.pitch_rate_dps = -imu_gx_dps;
    in.roll_rate_dps = -imu_gy_dps;
    in.yaw_rate_dps = imu_gz_dps;
    return in;
}

class FlightController {
public:
    explicit FlightController(const ControlConfig &cfg = ControlConfig{})
        : cfg_(cfg),
          roll_pid_(cfg.roll_rate),
          pitch_pid_(cfg.pitch_rate),
          yaw_pid_(cfg.yaw_rate) {}

    void setConfig(const ControlConfig &cfg) {
        cfg_ = cfg;
        roll_pid_.setConfig(cfg.roll_rate);
        pitch_pid_.setConfig(cfg.pitch_rate);
        yaw_pid_.setConfig(cfg.yaw_rate);
    }

    const ControlConfig &config() const { return cfg_; }

    void reset() {
        roll_pid_.reset();
        pitch_pid_.reset();
        yaw_pid_.reset();
    }

    ControlOutput update(const ControlInput &in, float dt_s) {
        ControlOutput out{};

        const float rc_throttle = clampf(in.rc_throttle, 0.0f, 1.0f);
        if (!in.armed || rc_throttle < cfg_.min_active_throttle) {
            reset();
            return out;  // All motors 0.0f
        }

        // 1. Clamp pilot sticks and compute outer-loop angle targets.
        const float rc_roll = clampf(in.rc_roll, -1.0f, 1.0f);
        const float rc_pitch = clampf(in.rc_pitch, -1.0f, 1.0f);
        const float rc_yaw = clampf(in.rc_yaw, -1.0f, 1.0f);

        const float target_roll_deg = rc_roll * cfg_.max_angle_deg;
        const float target_pitch_deg = rc_pitch * cfg_.max_angle_deg;

        // 2. Outer Angle-P loop -> target angular rates (deg/s).
        //    Yaw skips angle hold and commands angular rate directly.
        out.target_roll_rate_dps = clampf(
            (target_roll_deg - in.roll_deg) * cfg_.kp_angle_roll,
            -cfg_.max_rate_dps,
            cfg_.max_rate_dps);
        out.target_pitch_rate_dps = clampf(
            (target_pitch_deg - in.pitch_deg) * cfg_.kp_angle_pitch,
            -cfg_.max_rate_dps,
            cfg_.max_rate_dps);
        out.target_yaw_rate_dps = rc_yaw * cfg_.max_yaw_rate_dps;

        // 3. Inner Rate-PID loop -> symmetric mixer commands.
        const bool allow_i = (rc_throttle >= cfg_.idle_spin_throttle);
        out.u_roll = roll_pid_.step(out.target_roll_rate_dps, in.roll_rate_dps, dt_s, allow_i);
        out.u_pitch = pitch_pid_.step(out.target_pitch_rate_dps, in.pitch_rate_dps, dt_s, allow_i);
        out.u_yaw = yaw_pid_.step(out.target_yaw_rate_dps, in.yaw_rate_dps, dt_s, allow_i);

        // 4. Verified Props-Out X-Quad Mixer (Felix's F450 frame, orthogonal columns):
        //      M1 (GPIO1, Front-Right, CW ): T + P - R + Y
        //      M2 (GPIO2, Rear-Right,  CCW): T - P - R - Y
        //      M3 (GPIO3, Front-Left,  CCW): T + P + R - Y
        //      M4 (GPIO4, Rear-Left,   CW ): T - P + R + Y
        const float throttle = clampf(rc_throttle, cfg_.idle_spin_throttle, cfg_.max_throttle);
        float raw[4] = {
            throttle + out.u_pitch - out.u_roll + out.u_yaw,  // M1: FR CW
            throttle - out.u_pitch - out.u_roll - out.u_yaw,  // M2: RR CCW
            throttle + out.u_pitch + out.u_roll - out.u_yaw,  // M3: FL CCW
            throttle - out.u_pitch + out.u_roll + out.u_yaw,  // M4: RL CW
        };

        // 5. Throttle-shift desaturation: shift all 4 motors together on saturation
        //    so stabilizing torque differences survive near min/max throttle.
        float min_m = raw[0];
        float max_m = raw[0];
        for (int i = 1; i < 4; ++i) {
            min_m = std::min(min_m, raw[i]);
            max_m = std::max(max_m, raw[i]);
        }

        const bool hit_high = (max_m > cfg_.max_throttle);
        const bool hit_low = (min_m < cfg_.idle_spin_throttle);
        out.saturated = hit_high || hit_low;

        if (cfg_.enable_desaturation && out.saturated) {
            if (hit_high) {
                const float shift = max_m - cfg_.max_throttle;
                for (float &m : raw) {
                    m -= shift;
                }
            } else if (hit_low) {
                const float shift = cfg_.idle_spin_throttle - min_m;
                for (float &m : raw) {
                    m += shift;
                }
            }
        }

        for (int i = 0; i < 4; ++i) {
            out.motor[i] = clampf(raw[i], cfg_.idle_spin_throttle, cfg_.max_throttle);
        }
        return out;
    }

private:
    ControlConfig cfg_;
    PidController roll_pid_;
    PidController pitch_pid_;
    PidController yaw_pid_;
};

}  // namespace v2_control
