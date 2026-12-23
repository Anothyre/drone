#include "motors.h"

#include <math.h>

#include "board_v3.h"

constexpr uint8_t MotorBank::LEDC_CHANNELS[4];

float MotorBank::clampf(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

void MotorBank::begin() {
    armed_ = false;
    calibrating_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    watchdog_tripped_ = false;
    digitalWrite(board_v3::PIN_LED_ARMED, LOW);
    digitalWrite(board_v3::PIN_LED_ERROR, LOW);

    for (uint8_t i = 0; i < 4; ++i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcAttachChannel(board_v3::MOTOR_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS, LEDC_CHANNELS[i]);
#else
        ledcSetup(LEDC_CHANNELS[i], PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(board_v3::MOTOR_PINS[i], LEDC_CHANNELS[i]);
#endif
    }
    writeAllIdle();
}

void MotorBank::arm() {
    if (calibrating_) {
        return;
    }
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    writeAllIdle();
    armed_ = true;
    digitalWrite(board_v3::PIN_LED_ARMED, HIGH);
}

void MotorBank::disarm() {
    armed_ = false;
    calibrating_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    writeAllIdle();
    digitalWrite(board_v3::PIN_LED_ARMED, LOW);
    digitalWrite(board_v3::PIN_LED_ERROR, LOW);
}

bool MotorBank::startCalibration(bool battery_connected) {
    if (battery_connected) {
        disarm();
        return false;
    }
    armed_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    calibrating_ = true;
    cal_start_ms_ = millis();
    digitalWrite(board_v3::PIN_LED_ARMED, HIGH);
    digitalWrite(board_v3::PIN_LED_ERROR, HIGH);
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, PWM_MAX_US);
    }
    return true;
}

void MotorBank::writeChannelUs(uint8_t idx, uint16_t pulse_us) {
    if (idx >= 4) return;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > PWM_MAX_US) pulse_us = PWM_MAX_US;

    current_us_[idx] = pulse_us;
    const float period_us = 1000000.0f / static_cast<float>(PWM_FREQ_HZ);
    const uint32_t full_scale = 1UL << PWM_RES_BITS;
    const uint32_t duty = static_cast<uint32_t>(lroundf((pulse_us * full_scale) / period_us));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteChannel(LEDC_CHANNELS[idx], duty);
#else
    ledcWrite(LEDC_CHANNELS[idx], duty);
#endif
}

void MotorBank::writeAllIdle() {
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, PWM_MIN_US);
    }
}

bool MotorBank::startBenchPulse(uint8_t motor_idx, float throttle, uint32_t duration_ms) {
    if (!armed_ || calibrating_ || motor_idx >= 4) {
        return false;
    }
    if (duration_ms == 0) {
        return false;
    }
    if (duration_ms > 2500) {
        duration_ms = 2500;
    }

    writeAllIdle();
    viewer_cmd_active_ = false;
    pulse_motor_ = motor_idx;
    pulse_target_throttle_ = clampf(throttle, 0.0f, BENCH_MAX_THROTTLE);
    pulse_duration_ms_ = duration_ms;
    pulse_start_ms_ = millis();
    pulse_active_ = true;
    return true;
}

bool MotorBank::setBenchChannelUs(uint8_t motor_idx, uint16_t pulse_us) {
    if (!armed_ || calibrating_ || motor_idx >= 4) {
        return false;
    }
    pulse_active_ = false;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > VIEWER_BENCH_MAX_US) pulse_us = VIEWER_BENCH_MAX_US;
    writeChannelUs(motor_idx, pulse_us);
    viewer_last_cmd_ms_ = millis();
    viewer_cmd_active_ = (current_us_[0] > PWM_MIN_US || current_us_[1] > PWM_MIN_US ||
                          current_us_[2] > PWM_MIN_US || current_us_[3] > PWM_MIN_US);
    return true;
}

bool MotorBank::setBenchAllUs(uint16_t pulse_us) {
    if (!armed_ || calibrating_) {
        return false;
    }
    pulse_active_ = false;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > VIEWER_BENCH_MAX_US) pulse_us = VIEWER_BENCH_MAX_US;
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, pulse_us);
    }
    viewer_last_cmd_ms_ = millis();
    viewer_cmd_active_ = (pulse_us > PWM_MIN_US);
    return true;
}

bool MotorBank::consumeWatchdogTriggered() {
    const bool triggered = watchdog_tripped_;
    watchdog_tripped_ = false;
    return triggered;
}

void MotorBank::setThrottle(float m1, float m2, float m3, float m4) {
    if (!armed_ || calibrating_) {
        if (calibrating_) {
            disarm();
        } else {
            writeAllIdle();
        }
        return;
    }
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    const float cmds[4] = {m1, m2, m3, m4};
    for (uint8_t i = 0; i < 4; ++i) {
        const float t = clampf(cmds[i], 0.0f, max_throttle_);
        const uint16_t us = static_cast<uint16_t>(lroundf(PWM_MIN_US + t * (PWM_MAX_US - PWM_MIN_US)));
        writeChannelUs(i, us);
    }
}

void MotorBank::update() {
    if (calibrating_) {
        if (millis() - cal_start_ms_ >= CAL_TIMEOUT_MS) {
            disarm();
        }
        return;
    }
    if (armed_ && viewer_cmd_active_ && (millis() - viewer_last_cmd_ms_ >= VIEWER_WATCHDOG_MS)) {
        watchdog_tripped_ = true;
        disarm();
        return;
    }
    if (!armed_) {
        if (pulse_active_) {
            disarm();
        }
        return;
    }
    if (!pulse_active_) {
        return;
    }

    const uint32_t elapsed = millis() - pulse_start_ms_;
    if (elapsed >= pulse_duration_ms_) {
        pulse_active_ = false;
        writeAllIdle();
        return;
    }

    float scale = 1.0f;
    const uint32_t ramp = (RAMP_MS * 2 <= pulse_duration_ms_) ? RAMP_MS : (pulse_duration_ms_ / 2);
    if (elapsed < ramp && ramp > 0) {
        scale = static_cast<float>(elapsed) / static_cast<float>(ramp);
    } else if (elapsed > pulse_duration_ms_ - ramp && ramp > 0) {
        scale = static_cast<float>(pulse_duration_ms_ - elapsed) / static_cast<float>(ramp);
    }

    const float eff_throttle = clampf(pulse_target_throttle_ * scale, 0.0f, BENCH_MAX_THROTTLE);
    const uint16_t target_us = static_cast<uint16_t>(lroundf(PWM_MIN_US + eff_throttle * (PWM_MAX_US - PWM_MIN_US)));
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, (i == pulse_motor_) ? target_us : PWM_MIN_US);
    }
}

void MotorBank::printStatus(Stream &out) const {
    char active_buf[8] = "NONE";
    if (pulse_active_) {
        snprintf(active_buf, sizeof(active_buf), "M%u", static_cast<unsigned>(pulse_motor_ + 1));
    }
    out.printf("[MOTOR] armed=%s cal=%s freq=%luHz us=[%u,%u,%u,%u] active=%s\n",
               armed_ ? "YES" : "NO",
               calibrating_ ? "YES" : "NO",
               static_cast<unsigned long>(PWM_FREQ_HZ),
               current_us_[0], current_us_[1], current_us_[2], current_us_[3],
               active_buf);
}
