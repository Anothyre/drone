#pragma once

#include <Arduino.h>
#include <stdint.h>

/**
 * Safety-interlocked 4-channel ESC PWM driver for V3 hardware.
 * Uses LEDC channels 2-5 (Timers 1 & 2) so buzzer PWM on channel 0 cannot interfere.
 */
class MotorBank {
public:
    static constexpr uint32_t PWM_FREQ_HZ = 250;  // 4 ms period: 5x lower lag than 50 Hz, safe for generic 40A PWM ESCs & 2000 us cal
    static constexpr uint8_t PWM_RES_BITS = 14;
    static constexpr uint16_t PWM_MIN_US = 1000;
    static constexpr uint16_t PWM_MAX_US = 2000;
    static constexpr float BENCH_MAX_THROTTLE = 0.20f;   // 1200 us hard bench ceiling.
    static constexpr float FLIGHT_MAX_THROTTLE = 0.72f;  // Thermal cap for 9450 props on 4S.
    static constexpr uint32_t BENCH_PULSE_MAX_MS = 2000;
    static constexpr uint32_t RAMP_MS = 250;
    static constexpr uint32_t CAL_TIMEOUT_MS = 45000;
    static constexpr uint16_t VIEWER_BENCH_MAX_US = 1250;
    static constexpr uint32_t VIEWER_WATCHDOG_MS = 1500;

    void begin();
    void arm();
    void disarm();
    // ESC throttle-range calibration (2000 us on M1-M4). Refuses if battery is connected.
    bool startCalibration(bool battery_connected);

    // Stage 2 bench API: spins one motor for at most 2.0 s (2.5 s hard limit) with soft ramp.
    bool startBenchPulse(uint8_t motor_idx, float throttle, uint32_t duration_ms = BENCH_PULSE_MAX_MS);

    // 3D Viewer direct PWM bench API: clamped [1000..1250 us], auto-disarms after 1.5 s without refresh.
    bool setBenchChannelUs(uint8_t motor_idx, uint16_t pulse_us);
    bool setBenchAllUs(uint16_t pulse_us);
    bool consumeWatchdogTriggered();

    // Stage 3 flight API: applies normalized [0.0 .. max_throttle] commands when armed.
    void setThrottle(float m1, float m2, float m3, float m4);

    void update();
    void printStatus(Stream &out) const;

    bool isArmed() const { return armed_; }
    bool isCalibrating() const { return calibrating_; }
    uint16_t pulseUs(uint8_t idx) const { return (idx < 4) ? current_us_[idx] : PWM_MIN_US; }

private:
    void writeChannelUs(uint8_t idx, uint16_t pulse_us);
    void writeAllIdle();
    static float clampf(float val, float lo, float hi);

    static constexpr uint8_t LEDC_CHANNELS[4] = {2, 3, 4, 5};

    bool armed_ = false;
    bool calibrating_ = false;
    uint32_t cal_start_ms_ = 0;
    float max_throttle_ = FLIGHT_MAX_THROTTLE;
    uint16_t current_us_[4] = {PWM_MIN_US, PWM_MIN_US, PWM_MIN_US, PWM_MIN_US};

    bool pulse_active_ = false;
    uint8_t pulse_motor_ = 0;
    float pulse_target_throttle_ = 0.0f;
    uint32_t pulse_start_ms_ = 0;
    uint32_t pulse_duration_ms_ = 0;

    bool viewer_cmd_active_ = false;
    uint32_t viewer_last_cmd_ms_ = 0;
    bool watchdog_tripped_ = false;
};
