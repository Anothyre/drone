#include <Arduino.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>

#include "board_v3.h"
#include "motors.h"
#include "sensors.h"

namespace {

SensorHub sensors;
MotorBank motors;
bool stream_enabled = true;
uint32_t next_stream_us = 0;
float bench_throttle = 0.10f;  // 10% (1100 us) default bench pulse.

void lockSafeOutputs() {
    // Keep ESC PWM pins strictly LOW before LEDC attaches 1000 us idle signal.
    for (uint8_t pin : board_v3::MOTOR_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    pinMode(board_v3::PIN_SD_CS, OUTPUT);
    digitalWrite(board_v3::PIN_SD_CS, HIGH);

    pinMode(board_v3::PIN_BARO_CS, OUTPUT);
    digitalWrite(board_v3::PIN_BARO_CS, HIGH);

    pinMode(board_v3::PIN_IMU_RESET, OUTPUT);
    digitalWrite(board_v3::PIN_IMU_RESET, HIGH);

    pinMode(board_v3::PIN_BUZZER, OUTPUT);
    digitalWrite(board_v3::PIN_BUZZER, LOW);

    for (uint8_t pin : board_v3::LED_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
}

void runLedSweep(uint32_t step_ms = 35) {
    for (uint8_t pin : board_v3::LED_PINS) {
        digitalWrite(pin, HIGH);
        delay(step_ms);
        digitalWrite(pin, LOW);
    }
    digitalWrite(board_v3::PIN_LED_HEARTBEAT, HIGH);
    digitalWrite(board_v3::PIN_LED_ARMED, (motors.isArmed() || motors.isCalibrating()) ? HIGH : LOW);
    digitalWrite(board_v3::PIN_LED_ERROR, motors.isCalibrating() ? HIGH : LOW);
}

void runBuzzerChirp() {
    ledcSetup(0, 2700, 8);
    ledcAttachPin(board_v3::PIN_BUZZER, 0);
    ledcWrite(0, 128);
    delay(80);
    ledcWrite(0, 0);
    ledcDetachPin(board_v3::PIN_BUZZER);
    pinMode(board_v3::PIN_BUZZER, OUTPUT);
    digitalWrite(board_v3::PIN_BUZZER, LOW);
}

void runGpio0RcProbe() {
    const uint32_t strap_reg = *reinterpret_cast<volatile uint32_t *>(0x60004038UL);
    const uint32_t in_reg = *reinterpret_cast<volatile uint32_t *>(0x6000403CUL);
    Serial.printf("[GPIO0_PROBE] GPIO_STRAP_REG=0x%08lX GPIO_IN_REG=0x%08lX\n",
                  static_cast<unsigned long>(strap_reg), static_cast<unsigned long>(in_reg));

    pinMode(0, OUTPUT);
    digitalWrite(0, LOW);
    delay(30);
    int64_t t0 = esp_timer_get_time();
    pinMode(0, INPUT);
    bool rose_no_pullup = false;
    while ((esp_timer_get_time() - t0) < 50000LL) {
        if (digitalRead(0) == HIGH) {
            rose_no_pullup = true;
            break;
        }
    }
    Serial.printf("[GPIO0_PROBE] no_internal_pullup: rose=%s\n", rose_no_pullup ? "YES" : "NO");

    int64_t dt_min = INT64_MAX, dt_max = 0, dt_sum = 0;
    int ok_trials = 0;
    for (int i = 1; i <= 10; ++i) {
        pinMode(0, OUTPUT);
        digitalWrite(0, LOW);
        delay(30);
        t0 = esp_timer_get_time();
        pinMode(0, INPUT_PULLUP);
        int64_t dt_us = -1;
        while ((esp_timer_get_time() - t0) < 50000LL) {
            if (digitalRead(0) == HIGH) {
                dt_us = esp_timer_get_time() - t0;
                break;
            }
        }
        delay(30);
        if (dt_us >= 0) {
            ++ok_trials;
            if (dt_us < dt_min) dt_min = dt_us;
            if (dt_us > dt_max) dt_max = dt_us;
            dt_sum += dt_us;
        }
    }
    pinMode(0, INPUT_PULLUP);
    if (ok_trials > 0) {
        Serial.printf("[GPIO0_PROBE] summary(%d/10): min=%.2f ms avg=%.2f ms max=%.2f ms\n",
                      ok_trials, dt_min / 1000.0, (static_cast<double>(dt_sum) / ok_trials) / 1000.0,
                      dt_max / 1000.0);
    }
    Serial.println("=== GPIO0_PROBE_COMPLETE ===");
    next_stream_us = micros();
}

void emitViewerStream() {
    const ImuData &imu = sensors.imu();
    if (!imu.valid) {
        return;
    }
    // 50 Hz CSV consumed by firmware/tools/imu_viewer/server.py.
    Serial.printf("IMU,%lu,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%s,%02X,%lu\n",
                  static_cast<unsigned long>(imu.timestamp_ms),
                  imu.qw, imu.qx, imu.qy, imu.qz,
                  imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
                  imu.using_mag ? "NDOF" : "IMU",
                  imu.calib_raw,
                  static_cast<unsigned long>(imu.overrun_count));
}

void handleBenchMotorPulse(uint8_t motor_idx) {
    if (motors.isCalibrating()) {
        Serial.printf("[MOTOR] REFUSED M%u: calibration active (press SPACE)\n",
                      static_cast<unsigned>(motor_idx + 1));
        return;
    }
    if (!motors.isArmed()) {
        Serial.printf("[MOTOR] REFUSED M%u: system is DISARMED (send 'A' to arm)\n",
                      static_cast<unsigned>(motor_idx + 1));
        return;
    }
    const bool ok = motors.startBenchPulse(motor_idx, bench_throttle, MotorBank::BENCH_PULSE_MAX_MS);
    const unsigned pct = static_cast<unsigned>(lroundf(bench_throttle * 100.0f));
    const unsigned us = static_cast<unsigned>(lroundf(1000.0f + bench_throttle * 1000.0f));
    Serial.printf("[MOTOR] %s M%u pulse %u%% (%u us, %lums)\n",
                  ok ? "START" : "REFUSED",
                  static_cast<unsigned>(motor_idx + 1),
                  pct, us,
                  static_cast<unsigned long>(MotorBank::BENCH_PULSE_MAX_MS));
}

void adjustBenchThrottle(float delta) {
    bench_throttle += delta;
    if (bench_throttle < 0.06f) bench_throttle = 0.06f;
    if (bench_throttle > MotorBank::BENCH_MAX_THROTTLE) {
        bench_throttle = MotorBank::BENCH_MAX_THROTTLE;
    }
    const unsigned pct = static_cast<unsigned>(lroundf(bench_throttle * 100.0f));
    const unsigned us = static_cast<unsigned>(lroundf(1000.0f + bench_throttle * 1000.0f));
    Serial.printf("[MOTOR] bench_throttle=%u%% (%u us)\n", pct, us);
}

void handleSerialCommand(int ch) {
    switch (ch) {
        case ' ':
        case 'x':
        case 'X':
        case '0':
            motors.disarm();
            Serial.println("[MOTOR] KILL -> DISARMED (1000 us)");
            break;
        case 'A':
            if (motors.isCalibrating()) {
                Serial.println("[MOTOR] REFUSED ARM: calibration active (press SPACE)");
                break;
            }
            motors.arm();
            Serial.println("[MOTOR] ARMED (bench cap 20%, 1000 us idle)");
            break;
        case 'C': {
            sensors.refreshPower();
            const float batt_v = sensors.power().batt_v;
            if (batt_v >= 2.0f) {
                motors.disarm();
                Serial.printf("[MOTOR] CAL REFUSED: disconnect battery first! (batt=%.2f V)\n", batt_v);
                break;
            }
            motors.startCalibration(false);
            Serial.println("[MOTOR] CAL_HIGH (2000 us on M1-M4) -> Plug battery NOW, wait for 2 beeps, then press SPACE!");
            break;
        }
        case '1':
        case '2':
        case '3':
        case '4':
            handleBenchMotorPulse(static_cast<uint8_t>(ch - '1'));
            break;
        case '+':
        case '=':
            adjustBenchThrottle(0.02f);
            break;
        case '-':
        case '_':
            adjustBenchThrottle(-0.02f);
            break;
        case 'm':
        case 'M':
            motors.printStatus(Serial);
            break;
        case 'a':
            sensors.refreshPower();
            sensors.printReport(Serial);
            motors.printStatus(Serial);
            break;
        case 'i':
        case 'I':
            Serial.printf("[CMD] mode=IMU %s\n", sensors.setImuUseMag(false) ? "OK" : "FAILED");
            break;
        case 'n':
        case 'N':
            Serial.printf("[CMD] mode=NDOF %s\n", sensors.setImuUseMag(true) ? "OK" : "FAILED");
            break;
        case 'z':
        case 'Z':
            sensors.tareAltitude();
            Serial.println("[CMD] baro_tare=0.00 m");
            break;
        case 'b':
        case 'B':
            runBuzzerChirp();
            Serial.println("[CMD] buzzer=OK");
            break;
        case 'l':
        case 'L':
            runLedSweep(60);
            Serial.println("[CMD] led_sweep=OK");
            break;
        case 's':
        case 'S':
            stream_enabled = !stream_enabled;
            next_stream_us = micros();
            Serial.printf("[CMD] stream=%s\n", stream_enabled ? "ON" : "PAUSED");
            break;
        case 'r':
        case 'R':
            motors.disarm();
            Serial.printf("[CMD] imu_reinit=%s\n", sensors.reinitImu() ? "OK" : "FAILED");
            sensors.printReport(Serial);
            break;
        case 'g':
        case 'G':
            motors.disarm();
            runGpio0RcProbe();
            break;
        default:
            break;
    }
}

}  // namespace

void setup() {
    lockSafeOutputs();
    motors.begin();
    Serial.begin(115200);

    const uint32_t t0 = millis();
    while (!Serial && (millis() - t0 < 1500)) {
        delay(10);
    }
    delay(100);

    runLedSweep(35);
    sensors.begin();
    sensors.printReport(Serial);
    motors.printStatus(Serial);
    next_stream_us = micros();
}

void loop() {
    static uint32_t last_blink = 0;
    static bool led_on = true;
    if (millis() - last_blink >= 500) {
        last_blink = millis();
        led_on = !led_on;
        digitalWrite(board_v3::PIN_LED_HEARTBEAT, led_on ? HIGH : LOW);
    }

    // Check serial commands first so emergency KILL reacts immediately.
    while (Serial.available() > 0) {
        handleSerialCommand(Serial.read());
    }

    motors.update();
    sensors.update();

    if (stream_enabled) {
        const uint32_t now_us = micros();
        if (static_cast<int32_t>(now_us - next_stream_us) >= 0) {
            next_stream_us += 20000UL;  // 50 Hz
            if (static_cast<int32_t>(now_us - next_stream_us) > 40000L) {
                next_stream_us = now_us + 20000UL;
            }
            emitViewerStream();
        }
    }
}
