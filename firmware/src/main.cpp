#include <Arduino.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "board_v3.h"
#include "flight_controller.h"
#include "motors.h"
#include "sensors.h"
#include "udp_link.h"

namespace {

enum class FlightState : uint8_t {
    DISARMED = 0,
    ARMED = 1,
    CALIBRATING = 2,
    FAILSAFE = 3,
};

constexpr uint8_t EVENT_ARM_CMD = 4;
constexpr uint8_t EVENT_ABORT_CMD = 12;
constexpr uint8_t EVENT_LAND_CMD = 14;
constexpr uint32_t CTRL_PERIOD_US = 10000UL;  // 100 Hz

SensorHub sensors;
MotorBank motors;
UdpLink rc_link(board_v3::RC_LINK_TIMEOUT_MS);
v2_control::FlightController flight_ctrl;

FlightState flight_state = FlightState::DISARMED;
bool flight_control_active = false;
uint32_t last_ctrl_us = 0;
uint32_t next_ctrl_us = 0;
uint8_t prev_rc_event = 0;
v2_control::ControlInput last_ctrl_in{};
v2_control::ControlOutput last_ctrl_out{};

bool stream_enabled = true;
uint32_t next_stream_us = 0;
uint32_t stream_tick = 0;
float bench_throttle = 0.10f;  // 10% (1100 us) default bench pulse.

uint8_t led_mask = 0x01;
bool heartbeat_auto = true;
bool wifi_enabled = false;

bool in_bang_cmd = false;
char bang_buf[48] = {};
size_t bang_len = 0;
uint32_t bang_start_ms = 0;

void setLedBit(uint8_t idx, bool on) {
    if (idx >= 7) {
        return;
    }
    digitalWrite(board_v3::LED_PINS[idx], on ? HIGH : LOW);
    if (on) {
        led_mask |= static_cast<uint8_t>(1U << idx);
    } else {
        led_mask &= static_cast<uint8_t>(~(1U << idx));
    }
}

void syncMotorLeds() {
    setLedBit(1, motors.isArmed() || motors.isCalibrating());
    setLedBit(2, motors.isCalibrating());
}

void setWifiAp(bool enable) {
    if (enable) {
        WiFi.mode(WIFI_AP);
        WiFi.setSleep(false);
        if (WiFi.softAP(board_v3::WIFI_AP_SSID)) {
            WiFi.setSleep(false);
            wifi_enabled = true;
            rc_link.begin(board_v3::UDP_CTRL_PORT);
            setLedBit(5, true);
            Serial.printf("[CMD] wifi=ON ip=%s\n", WiFi.softAPIP().toString().c_str());
        } else {
            rc_link.stop();
            wifi_enabled = false;
            setLedBit(5, false);
            WiFi.mode(WIFI_OFF);
            Serial.println("[CMD] wifi=OFF");
        }
    } else {
        rc_link.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        wifi_enabled = false;
        setLedBit(5, false);
        Serial.println("[CMD] wifi=OFF");
    }
}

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
    led_mask = 0;
}

void runLedSweep(uint32_t step_ms = 35) {
    const uint8_t saved_mask = led_mask;
    for (uint8_t pin : board_v3::LED_PINS) {
        digitalWrite(pin, HIGH);
        delay(step_ms);
        digitalWrite(pin, LOW);
    }
    for (uint8_t i = 0; i < 7; ++i) {
        setLedBit(i, (saved_mask & (1U << i)) != 0);
    }
    if (heartbeat_auto) {
        setLedBit(0, true);
    }
    setLedBit(5, wifi_enabled);
    syncMotorLeds();
}

void runBuzzerChirp() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(board_v3::PIN_BUZZER, 2700, 8, 0);
    ledcWriteChannel(0, 128);
    delay(80);
    ledcWriteChannel(0, 0);
    ledcDetach(board_v3::PIN_BUZZER);
#else
    ledcSetup(0, 2700, 8);
    ledcAttachPin(board_v3::PIN_BUZZER, 0);
    ledcWrite(0, 128);
    delay(80);
    ledcWrite(0, 0);
    ledcDetachPin(board_v3::PIN_BUZZER);
#endif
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
    next_ctrl_us = micros();
    next_stream_us = next_ctrl_us;
}

void emitUdpTelemetry() {
    if (!wifi_enabled || !rc_link.hasPeer()) {
        return;
    }

    const ImuData &imu = sensors.imu();
    const BaroData &baro = sensors.baro();
    const PowerData &power = sensors.power();
    const GpsData &gps = sensors.gps();
    const RcCommand &rc = rc_link.command();

    UdpLink::TelemetryPacketWire pkt{};
    pkt.timestamp_ms = millis();
    pkt.qw = imu.qw;
    pkt.qx = imu.qx;
    pkt.qy = imu.qy;
    pkt.qz = imu.qz;
    pkt.gx_dps = imu.gyro_x_dps;
    pkt.gy_dps = imu.gyro_y_dps;
    pkt.gz_dps = imu.gyro_z_dps;
    pkt.roll_deg = imu.roll_deg;
    pkt.pitch_deg = imu.pitch_deg;
    pkt.yaw_deg = imu.yaw_deg;
    pkt.baro_alt_m = baro.valid ? baro.altitude_m : 0.0f;
    pkt.baro_temp_c = baro.valid ? baro.temp_c : 0.0f;
    pkt.batt_v = power.batt_v;
    pkt.curr_a = power.curr_a;
    for (uint8_t i = 0; i < 4; ++i) {
        pkt.motor_us[i] = motors.pulseUs(i);
    }

    if (motors.isCalibrating()) {
        pkt.state = static_cast<uint8_t>(FlightState::CALIBRATING);
    } else if (motors.isArmed()) {
        pkt.state = static_cast<uint8_t>(FlightState::ARMED);
    } else {
        pkt.state = static_cast<uint8_t>(flight_state);
    }

    // Body-frame angles matching Felix's F450 frame (Front = white arms / XT60).
    pkt.roll_deg = -imu.pitch_deg;
    pkt.pitch_deg = -imu.roll_deg;
    pkt.yaw_deg = imu.yaw_deg;

    uint8_t flags = 0;
    if (imu.valid) flags |= static_cast<uint8_t>(1U << 0);
    if (baro.valid) flags |= static_cast<uint8_t>(1U << 1);
    if (rc.link_alive) flags |= static_cast<uint8_t>(1U << 2);
    if (power.on_battery) flags |= static_cast<uint8_t>(1U << 3);
    if (gps.has_fix) flags |= static_cast<uint8_t>(1U << 4);
    if (wifi_enabled) flags |= static_cast<uint8_t>(1U << 5);
    if (imu.using_mag) flags |= static_cast<uint8_t>(1U << 6);
    pkt.flags = flags;
    pkt.rc_rx_pps = rc.rx_pps;

    rc_link.sendTelemetry(board_v3::UDP_TELEM_PORT, pkt);
}

void emitViewerStream() {
    const ImuData &imu = sensors.imu();
    const unsigned long now_ms = static_cast<unsigned long>(millis());

    // 50 Hz IMU stream consumed by firmware/tools/imu_viewer/server.py.
    if (imu.valid) {
        Serial.printf("IMU,%lu,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%s,%02X,%lu\n",
                      static_cast<unsigned long>(imu.timestamp_ms),
                      imu.qw, imu.qx, imu.qy, imu.qz,
                      imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
                      imu.using_mag ? "NDOF" : "IMU",
                      imu.calib_raw,
                      static_cast<unsigned long>(imu.overrun_count));
    }

    // 10 Hz native ENV, MOT, and MAG streams.
    if ((stream_tick % 5) == 0) {
        const BaroData &baro = sensors.baro();
        const PowerData &power = sensors.power();
        Serial.printf("ENV,%lu,%.2f,%.2f,%.2f,%.2f,%u,%u,%u\n",
                      now_ms,
                      baro.valid ? (baro.pressure_hpa * 100.0f) : 0.0f,
                      baro.valid ? baro.temp_c : 0.0f,
                      power.batt_v,
                      power.curr_a,
                      static_cast<unsigned>(led_mask),
                      wifi_enabled ? 1U : 0U,
                      motors.isArmed() ? 1U : 0U);
        Serial.printf("MOT,%lu,%u,%u,%u,%u\n",
                      now_ms,
                      motors.pulseUs(0),
                      motors.pulseUs(1),
                      motors.pulseUs(2),
                      motors.pulseUs(3));
        if (imu.valid) {
            Serial.printf("MAG,%lu,%.2f,%.2f,%.2f\n",
                          static_cast<unsigned long>(imu.timestamp_ms),
                          imu.mag_x_ut,
                          imu.mag_y_ut,
                          imu.mag_z_ut);
        }
    }

    // 2 Hz native GPS stream.
    if ((stream_tick % 25) == 0) {
        const GpsData &gps = sensors.gps();
        Serial.printf("GPS,%lu,%u,%u,%u,%.6f,%.6f,%.1f\n",
                      now_ms,
                      gps.detected ? 1U : 0U,
                      gps.has_fix ? 3U : 0U,
                      static_cast<unsigned>(gps.satellites),
                      gps.lat_deg,
                      gps.lon_deg,
                      gps.altitude_m);
    }

    ++stream_tick;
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

void disarmAll(FlightState next_state, const char *reason) {
    motors.disarm();
    flight_control_active = false;
    flight_ctrl.reset();
    last_ctrl_out = {};
    flight_state = next_state;
    syncMotorLeds();
    if (next_state == FlightState::FAILSAFE) {
        setLedBit(2, true);  // Keep Error LED lit until failsafe clears.
    }
    if (reason) {
        Serial.printf("[FLIGHT] %s\n", reason);
    }
}

void printPidConfig(Stream &out) {
    const v2_control::ControlConfig &c = flight_ctrl.config();
    out.printf("[PID] ang=%.2f maxA=%.0f rp=(%.5f,%.5f,%.6f@%.0fHz) yaw=(%.5f,%.5f) cap=%.2f idle=%.2f\n",
               c.kp_angle_roll,
               c.max_angle_deg,
               c.roll_rate.kp, c.roll_rate.ki, c.roll_rate.kd, c.roll_rate.d_cutoff_hz,
               c.yaw_rate.kp, c.yaw_rate.ki,
               c.max_throttle,
               c.idle_spin_throttle);
}

void applyPidTune(const PidTuneCommand &t) {
    v2_control::ControlConfig cfg = flight_ctrl.config();
    cfg.kp_angle_roll = t.kp_angle;
    cfg.kp_angle_pitch = t.kp_angle;
    cfg.roll_rate.kp = t.rp_kp;
    cfg.roll_rate.ki = t.rp_ki;
    cfg.roll_rate.kd = t.rp_kd;
    cfg.roll_rate.d_cutoff_hz = t.rp_d_cutoff_hz;
    cfg.pitch_rate.kp = t.rp_kp;
    cfg.pitch_rate.ki = t.rp_ki;
    cfg.pitch_rate.kd = t.rp_kd;
    cfg.pitch_rate.d_cutoff_hz = t.rp_d_cutoff_hz;
    cfg.yaw_rate.kp = t.yaw_kp;
    cfg.yaw_rate.ki = t.yaw_ki;
    cfg.max_angle_deg = t.max_angle_deg;
    cfg.max_throttle = t.max_throttle;
    cfg.idle_spin_throttle = t.idle_spin;
    flight_ctrl.setConfig(cfg);
    if (!motors.isArmed()) {
        flight_ctrl.reset();
    }
    Serial.printf("[PID] LIVE_UPDATE seq=%u ", static_cast<unsigned>(t.seq));
    printPidConfig(Serial);
}

void printControlStatus(Stream &out) {
    const ImuData &imu = sensors.imu();
    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    const char *st_name = "DISARMED";
    switch (flight_state) {
        case FlightState::ARMED:
            st_name = "ARMED";
            break;
        case FlightState::CALIBRATING:
            st_name = "CALIBRATING";
            break;
        case FlightState::FAILSAFE:
            st_name = "FAILSAFE";
            break;
        default:
            break;
    }
    out.printf("[CTRL]  state=%s active=%s body_RP=(%.1f, %.1f) deg tgt_rate=(%.1f, %.1f, %.1f) dps u=(%.3f, %.3f, %.3f) mot=[%u,%u,%u,%u]\n",
               st_name,
               flight_control_active ? "YES" : "NO",
               body_roll, body_pitch,
               last_ctrl_out.target_roll_rate_dps,
               last_ctrl_out.target_pitch_rate_dps,
               last_ctrl_out.target_yaw_rate_dps,
               last_ctrl_out.u_roll,
               last_ctrl_out.u_pitch,
               last_ctrl_out.u_yaw,
               motors.pulseUs(0), motors.pulseUs(1), motors.pulseUs(2), motors.pulseUs(3));
}

void tryArmFlight() {
    if (motors.isCalibrating()) {
        Serial.println("[FLIGHT] ARM REFUSED: calibration active");
        return;
    }
    if (!rc_link.isLinkAlive()) {
        Serial.println("[FLIGHT] ARM REFUSED: no RC link");
        return;
    }
    const ImuData &imu = sensors.imu();
    if (!imu.valid) {
        Serial.println("[FLIGHT] ARM REFUSED: IMU not valid");
        return;
    }
    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    if (fabsf(body_roll) > 15.0f || fabsf(body_pitch) > 15.0f) {
        Serial.printf("[FLIGHT] ARM REFUSED: not level (R=%.1f P=%.1f deg)\n", body_roll, body_pitch);
        return;
    }
    if (rc_link.command().throttle >= 0.03f) {
        Serial.printf("[FLIGHT] ARM REFUSED: throttle not zero (%.2f)\n", rc_link.command().throttle);
        return;
    }
    const PowerData &power = sensors.power();
    if (power.on_battery && power.batt_v < 13.2f) {
        Serial.printf("[FLIGHT] ARM REFUSED: 4S battery empty (%.2f V < 13.20 V)\n", power.batt_v);
        return;
    }

    motors.arm();
    flight_ctrl.reset();
    last_ctrl_out = {};
    flight_control_active = true;
    flight_state = FlightState::ARMED;
    last_ctrl_us = micros();
    syncMotorLeds();
    runBuzzerChirp();
    Serial.println("[FLIGHT] ARMED (Stage 3 PID active, cap=72%)");
}

void stepFlightControl() {
    const RcCommand &rc = rc_link.command();
    const uint8_t evt = rc.event;
    const bool rising_edge = (evt != prev_rc_event);
    prev_rc_event = evt;

    // ABORT (12) always disarms immediately regardless of edge or control mode.
    if (evt == EVENT_ABORT_CMD && (motors.isArmed() || flight_control_active || flight_state == FlightState::ARMED)) {
        disarmAll(FlightState::DISARMED, "ABORT -> DISARMED");
        return;
    }

    if (rising_edge) {
        if (evt == EVENT_ARM_CMD && !motors.isArmed() && !flight_control_active) {
            tryArmFlight();
        } else if (evt == EVENT_LAND_CMD && flight_control_active && rc.throttle < 0.08f) {
            disarmAll(FlightState::DISARMED, "LAND -> DISARMED");
            return;
        }
    }

    // Clear FAILSAFE once RC link is back and throttle is zero.
    if (flight_state == FlightState::FAILSAFE && !motors.isArmed() &&
        rc.link_alive && rc.throttle < 0.03f) {
        flight_state = FlightState::DISARMED;
        syncMotorLeds();
        Serial.println("[FLIGHT] FAILSAFE cleared -> DISARMED");
    }

    if (!flight_control_active) {
        return;
    }
    if (!motors.isArmed()) {
        flight_control_active = false;
        flight_ctrl.reset();
        last_ctrl_out = {};
        if (flight_state == FlightState::ARMED) {
            flight_state = FlightState::DISARMED;
        }
        return;
    }
    if (!rc.link_alive) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: RC link lost -> DISARMED");
        return;
    }

    const ImuData &imu = sensors.imu();
    if (!imu.valid) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: IMU lost -> DISARMED");
        return;
    }

    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    if (rc.throttle >= flight_ctrl.config().min_active_throttle &&
        (fabsf(body_roll) > 65.0f || fabsf(body_pitch) > 65.0f)) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: tilt > 65 deg -> DISARMED");
        return;
    }

    const uint32_t now_us = micros();
    float dt_s = static_cast<float>(now_us - last_ctrl_us) * 1.0e-6f;
    last_ctrl_us = now_us;
    if (dt_s <= 0.0f || dt_s > 0.05f) {
        dt_s = 0.01f;
    }

    last_ctrl_in = v2_control::makeInputFromFelixFrame(
        true,
        rc.roll, rc.pitch, rc.yaw, rc.throttle,
        imu.roll_deg, imu.pitch_deg,
        imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps);
    last_ctrl_out = flight_ctrl.update(last_ctrl_in, dt_s);
    motors.setThrottle(last_ctrl_out.motor[0], last_ctrl_out.motor[1],
                       last_ctrl_out.motor[2], last_ctrl_out.motor[3]);
}

void handleSerialCommand(int ch) {
    switch (ch) {
        case ' ':
        case 'x':
        case 'X':
        case '0':
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.println("[MOTOR] KILL -> DISARMED (1000 us)");
            break;
        // Motor arm, calibration, and pulse commands require '!'-framed syntax
        // (!ARM 1, !CAL, !PULSE <1-4>) to prevent accidental triggers from echo or ModemManager.
        case 'c':
            printControlStatus(Serial);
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
            rc_link.printStatus(Serial);
            break;
        case 'u':
        case 'U':
            rc_link.printStatus(Serial);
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
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.printf("[CMD] imu_reinit=%s\n", sensors.reinitImu() ? "OK" : "FAILED");
            sensors.printReport(Serial);
            break;
        case 'g':
        case 'G':
            disarmAll(FlightState::DISARMED, nullptr);
            runGpio0RcProbe();
            break;
        default:
            break;
    }
}

void handleBangCommand(const char *line) {
    if (strcmp(line, "STOP") == 0) {
        disarmAll(FlightState::DISARMED, nullptr);
        Serial.println("[CMD] STOP");
        return;
    }
    if (strcmp(line, "PID") == 0) {
        printPidConfig(Serial);
        return;
    }
    if (strcmp(line, "PID RESET") == 0) {
        flight_ctrl.setConfig(v2_control::ControlConfig{});
        if (!motors.isArmed()) {
            flight_ctrl.reset();
        }
        Serial.print("[PID] RESET ");
        printPidConfig(Serial);
        return;
    }
    if (strncmp(line, "ARM ", 4) == 0) {
        const int val = atoi(line + 4);
        if (val != 0) {
            if (motors.isCalibrating()) {
                Serial.println("[CMD] armed=REFUSED");
                return;
            }
            flight_control_active = false;
            flight_ctrl.reset();
            last_ctrl_out = {};
            motors.arm();
            flight_state = FlightState::ARMED;
            syncMotorLeds();
            Serial.println("[CMD] armed=1");
        } else {
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.println("[CMD] armed=0");
        }
        return;
    }
    if (strcmp(line, "CAL") == 0) {
        sensors.refreshPower();
        const float batt_v = sensors.power().batt_v;
        if (batt_v >= 2.0f) {
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.printf("[MOTOR] CAL REFUSED: disconnect battery first! (batt=%.2f V)\n", batt_v);
            return;
        }
        flight_control_active = false;
        flight_ctrl.reset();
        last_ctrl_out = {};
        motors.startCalibration(false);
        flight_state = FlightState::CALIBRATING;
        syncMotorLeds();
        Serial.println("[MOTOR] CAL_HIGH (2000 us on M1-M4) -> Plug battery NOW, wait for 2 beeps, then press SPACE or send !STOP!");
        return;
    }
    if (strncmp(line, "PULSE ", 6) == 0) {
        char *endp = nullptr;
        const long ch = strtol(line + 6, &endp, 10);
        if (endp == line + 6 || ch < 1 || ch > 4) {
            Serial.println("[MOTOR] REFUSED PULSE: channel must be 1..4");
            return;
        }
        handleBenchMotorPulse(static_cast<uint8_t>(ch - 1));
        return;
    }
    if (strncmp(line, "MOT ", 4) == 0) {
        const char *args = line + 4;
        if (strncmp(args, "ALL ", 4) == 0) {
            char *endp = nullptr;
            const long raw_us = strtol(args + 4, &endp, 10);
            if (endp == args + 4) {
                Serial.println("[CMD] mot REFUSED");
                return;
            }
            long clamped = raw_us;
            if (clamped < MotorBank::PWM_MIN_US) clamped = MotorBank::PWM_MIN_US;
            if (clamped > MotorBank::VIEWER_BENCH_MAX_US) clamped = MotorBank::VIEWER_BENCH_MAX_US;
            const uint16_t us = static_cast<uint16_t>(clamped);
            if (motors.setBenchAllUs(us)) {
                Serial.printf("[CMD] mot ALL=%u\n", static_cast<unsigned>(us));
            } else {
                Serial.println("[CMD] mot REFUSED");
            }
            return;
        }
        char *endp = nullptr;
        const long ch = strtol(args, &endp, 10);
        if (endp == args || ch < 1 || ch > 4) {
            Serial.println("[CMD] mot REFUSED");
            return;
        }
        char *endp2 = nullptr;
        const long raw_us = strtol(endp, &endp2, 10);
        if (endp2 == endp) {
            Serial.println("[CMD] mot REFUSED");
            return;
        }
        long clamped = raw_us;
        if (clamped < MotorBank::PWM_MIN_US) clamped = MotorBank::PWM_MIN_US;
        if (clamped > MotorBank::VIEWER_BENCH_MAX_US) clamped = MotorBank::VIEWER_BENCH_MAX_US;
        const uint16_t us = static_cast<uint16_t>(clamped);
        if (motors.setBenchChannelUs(static_cast<uint8_t>(ch - 1), us)) {
            Serial.printf("[CMD] mot %u=%u\n", static_cast<unsigned>(ch), static_cast<unsigned>(us));
        } else {
            Serial.println("[CMD] mot REFUSED");
        }
        return;
    }
    if (strncmp(line, "LED ", 4) == 0) {
        const char *args = line + 4;
        if (strncmp(args, "ALL ", 4) == 0) {
            const bool val = (atoi(args + 4) != 0);
            heartbeat_auto = false;
            for (uint8_t i = 0; i < 7; ++i) {
                setLedBit(i, val);
            }
            Serial.printf("[CMD] led ALL=%d\n", val ? 1 : 0);
            return;
        }
        char *endp = nullptr;
        const long idx = strtol(args, &endp, 10);
        if (endp == args || idx < 0 || idx > 6) {
            return;
        }
        const bool val = (atoi(endp) != 0);
        if (idx == 0) {
            heartbeat_auto = false;
        }
        setLedBit(static_cast<uint8_t>(idx), val);
        Serial.printf("[CMD] led %ld=%d\n", idx, val ? 1 : 0);
        return;
    }
    if (strncmp(line, "WIFI ", 5) == 0) {
        setWifiAp(atoi(line + 5) != 0);
        return;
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
    setWifiAp(true);
    sensors.printReport(Serial);
    motors.printStatus(Serial);
    rc_link.printStatus(Serial);
    next_ctrl_us = micros();
    next_stream_us = next_ctrl_us;
}

void loop() {
    static uint32_t last_blink = 0;
    static bool led_on = true;
    if (millis() - last_blink >= 500) {
        last_blink = millis();
        led_on = !led_on;
        if (heartbeat_auto) {
            setLedBit(0, led_on);
        }
    }

    if (in_bang_cmd && (millis() - bang_start_ms >= 250)) {
        in_bang_cmd = false;
        bang_len = 0;
    }

    // Check serial commands first so emergency KILL reacts immediately.
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (in_bang_cmd) {
            if (ch == '\n' || ch == '\r') {
                bang_buf[bang_len] = '\0';
                in_bang_cmd = false;
                bang_len = 0;
                handleBangCommand(bang_buf);
            } else if (bang_len + 1 < sizeof(bang_buf)) {
                bang_buf[bang_len++] = static_cast<char>(ch);
            } else {
                in_bang_cmd = false;
                bang_len = 0;
            }
            continue;
        }
        if (ch == '!') {
            in_bang_cmd = true;
            bang_len = 0;
            bang_start_ms = millis();
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            continue;
        }
        handleSerialCommand(ch);
    }

    motors.update();
    if (motors.consumeWatchdogTriggered()) {
        disarmAll(FlightState::FAILSAFE, nullptr);
        Serial.println("[CMD] watchdog=STOP");
    }
    rc_link.poll();
    PidTuneCommand tune{};
    if (rc_link.consumeTune(tune)) {
        applyPidTune(tune);
    }
    sensors.update();

    const uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - next_ctrl_us) >= 0) {
        next_ctrl_us += CTRL_PERIOD_US;  // 100 Hz
        if (static_cast<int32_t>(now_us - next_ctrl_us) > 30000L) {
            next_ctrl_us = now_us + CTRL_PERIOD_US;
        }
        stepFlightControl();
    }

    if (static_cast<int32_t>(now_us - next_stream_us) >= 0) {
        next_stream_us += 20000UL;  // 50 Hz
        if (static_cast<int32_t>(now_us - next_stream_us) > 40000L) {
            next_stream_us = now_us + 20000UL;
        }
        if (stream_enabled) {
            emitViewerStream();
        }
        emitUdpTelemetry();
    }
}
