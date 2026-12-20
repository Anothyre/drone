#include "sensors.h"

#include <math.h>

#include "board_v3.h"

namespace {

constexpr uint32_t IMU_PERIOD_US = 10000UL;   // 100 Hz
constexpr uint32_t BARO_PERIOD_MS = 100UL;    // 10 Hz
constexpr uint32_t POWER_PERIOD_MS = 500UL;   // 2 Hz
constexpr float BARO_EMA_ALPHA = 0.25f;
constexpr float RAD_TO_DEG_F = 57.2957795f;

int16_t readI16(const uint8_t *p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

}  // namespace

bool SensorHub::begin() {
    initAdc();
    updatePower();

    const bool baro_ok = initBaro();
    const bool imu_ok = initImu(false);  // Default: IMU mode (without magnetometer).
    gps_drv_.begin(Serial2, board_v3::PIN_GPS_TX, board_v3::PIN_GPS_RX, 9600);
    state_.gps = gps_drv_.data();

    const uint32_t now_ms = millis();
    next_imu_us_ = micros();
    next_baro_ms_ = now_ms + BARO_PERIOD_MS;
    next_power_ms_ = now_ms + POWER_PERIOD_MS;
    return baro_ok && imu_ok;
}

void SensorHub::update() {
    gps_drv_.poll();
    state_.gps = gps_drv_.data();

    if (imu_ready_) {
        const uint32_t now_us = micros();
        if (static_cast<int32_t>(now_us - next_imu_us_) >= 0) {
            next_imu_us_ += IMU_PERIOD_US;
            if (static_cast<int32_t>(now_us - next_imu_us_) > 20000L) {
                next_imu_us_ = now_us + IMU_PERIOD_US;
            }
            updateImu();
        }
    }

    const uint32_t now_ms = millis();
    if (baro_ready_ && static_cast<int32_t>(now_ms - next_baro_ms_) >= 0) {
        next_baro_ms_ = now_ms + BARO_PERIOD_MS;
        updateBaro();
    }
    if (static_cast<int32_t>(now_ms - next_power_ms_) >= 0) {
        next_power_ms_ = now_ms + POWER_PERIOD_MS;
        updatePower();
    }
}

bool SensorHub::initBaro() {
    baro_ready_ = baro_drv_.begin(
        fspi_, board_v3::PIN_SPI_SCK, board_v3::PIN_SPI_MISO, board_v3::PIN_SPI_MOSI, board_v3::PIN_BARO_CS);
    if (!baro_ready_) {
        state_.baro.valid = false;
        return false;
    }

    float t = 0.0f;
    float p = 0.0f;
    baro_drv_.readSample(t, p);
    ref_pressure_hpa_ = (p > 300.0f && p < 1200.0f) ? p : 1013.25f;

    state_.baro.valid = true;
    state_.baro.timestamp_ms = millis();
    state_.baro.temp_c = t;
    state_.baro.pressure_hpa = p;
    state_.baro.raw_altitude_m = 0.0f;
    state_.baro.altitude_m = 0.0f;
    return true;
}

bool SensorHub::initImu(bool enable_mag) {
    imu_ready_ = false;
    state_.imu.valid = false;
    imu_drv_.begin(Serial1, board_v3::PIN_IMU_RX, board_v3::PIN_IMU_TX, board_v3::PIN_IMU_RESET,
                   board_v3::IMU_UART_BAUD);

    // Ensure at least 750 ms from MCU boot before first BNO055 probe.
    if (millis() < 750) {
        delay(750 - millis());
    }

    uint8_t id = 0;
    uint8_t raw_st = 0;
    Bno055Uart::Status st = Bno055Uart::Status::ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        raw_st = 0;
        st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
        if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
            break;
        }
        delay(100);
    }

    // Only pulse GPIO7 ~RESET if the IMU did not already respond cleanly.
    if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
        Serial.printf("[IMU_DIAG] pre_reset st=%u raw=0x%02X id=0x%02X\n",
                      static_cast<unsigned>(st), raw_st, id);

        // 1) Long GPIO7 hard reset with GPIO43/44 cleanly detached from UART0.
        Serial1.end();
        pinMode(board_v3::PIN_IMU_TX, OUTPUT);
        digitalWrite(board_v3::PIN_IMU_TX, HIGH);
        imu_drv_.hardReset(100, 900, false);
        imu_drv_.begin(Serial1, board_v3::PIN_IMU_RX, board_v3::PIN_IMU_TX, board_v3::PIN_IMU_RESET,
                       board_v3::IMU_UART_BAUD);
        for (int attempt = 1; attempt <= 3; ++attempt) {
            raw_st = 0;
            st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
            if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
                break;
            }
            delay(150);
        }

        // 2) Fallback: TX-low hard reset.
        if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
            Serial.printf("[IMU_DIAG] post_hard_reset st=%u raw=0x%02X id=0x%02X\n",
                          static_cast<unsigned>(st), raw_st, id);
            imu_drv_.hardReset(100, 900, true);
            raw_st = 0;
            st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
        }

        // 3) Fallback: UART-only soft reset (150 ms TX idle clears BNO055 parser timeout).
        if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
            delay(150);
            while (Serial1.available() > 0) {
                (void)Serial1.read();
            }
            uint8_t wr_raw = 0;
            (void)imu_drv_.writeReg(Bno055Uart::REG_SYS_TRIGGER, Bno055Uart::SYS_TRIGGER_RST_SYS, &wr_raw);
            delay(850);
            for (int attempt = 1; attempt <= 3; ++attempt) {
                raw_st = 0;
                st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
                if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
                    break;
                }
                delay(100);
            }
            Serial.printf("[IMU_DIAG] post_soft_reset st=%u raw=0x%02X id=0x%02X\n",
                          static_cast<unsigned>(st), raw_st, id);
        }
    }

    if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
        return false;
    }

    Bno055Uart::Status cfg_st = imu_drv_.setAxisRemap(board_v3::IMU_AXIS_MAP_CONFIG, board_v3::IMU_AXIS_MAP_SIGN);
    if (cfg_st != Bno055Uart::Status::OK) {
        Serial.printf("[IMU_DIAG] remap_or_mode_fail step=remap st=%u\n", static_cast<unsigned>(cfg_st));
        return false;
    }

    const uint8_t target_mode = enable_mag ? Bno055Uart::OPR_MODE_NDOF : Bno055Uart::OPR_MODE_IMU;
    cfg_st = imu_drv_.configureMode(target_mode);
    if (cfg_st != Bno055Uart::Status::OK) {
        Serial.printf("[IMU_DIAG] remap_or_mode_fail step=mode st=%u\n", static_cast<unsigned>(cfg_st));
        return false;
    }

    state_.imu.using_mag = enable_mag;
    state_.imu.overrun_count = 0;
    imu_sample_idx_ = 0;
    imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &state_.imu.calib_raw, 1);
    state_.imu.calib_sys = (state_.imu.calib_raw >> 6) & 0x03;
    state_.imu.calib_gyro = (state_.imu.calib_raw >> 4) & 0x03;
    state_.imu.calib_accel = (state_.imu.calib_raw >> 2) & 0x03;
    state_.imu.calib_mag = state_.imu.calib_raw & 0x03;

    imu_ready_ = true;
    updateImu();
    next_imu_us_ = micros() + IMU_PERIOD_US;
    return true;
}

void SensorHub::initAdc() {
    analogReadResolution(12);
    analogSetPinAttenuation(board_v3::PIN_BATT_ADC, ADC_11db);
    analogSetPinAttenuation(board_v3::PIN_CURR_ADC, ADC_11db);
}

bool SensorHub::setImuUseMag(bool enable_mag) {
    if (!imu_ready_) {
        return initImu(enable_mag);
    }
    if (imu_drv_.setAxisRemap(board_v3::IMU_AXIS_MAP_CONFIG, board_v3::IMU_AXIS_MAP_SIGN) !=
        Bno055Uart::Status::OK) {
        return false;
    }

    const uint8_t target_mode = enable_mag ? Bno055Uart::OPR_MODE_NDOF : Bno055Uart::OPR_MODE_IMU;
    if (imu_drv_.configureMode(target_mode) != Bno055Uart::Status::OK) {
        return false;
    }
    state_.imu.using_mag = enable_mag;
    imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &state_.imu.calib_raw, 1);
    next_imu_us_ = micros() + IMU_PERIOD_US;
    return true;
}

bool SensorHub::reinitImu() {
    return initImu(state_.imu.using_mag);
}

void SensorHub::tareAltitude() {
    if (baro_ready_ && state_.baro.pressure_hpa > 300.0f) {
        ref_pressure_hpa_ = state_.baro.pressure_hpa;
        state_.baro.raw_altitude_m = 0.0f;
        state_.baro.altitude_m = 0.0f;
    }
}

void SensorHub::updateImu() {
    // 26-byte burst (0x0E..0x27): Mag(6B) + Gyro(6B) + Euler(6B) + Quaternion(8B).
    uint8_t buf[26] = {};
    Bno055Uart::Status st = imu_drv_.readRegs(Bno055Uart::REG_MAG_DATA_X_LSB, buf, sizeof(buf));
    if (st == Bno055Uart::Status::ERR_BUS_OVERRUN) {
        ++state_.imu.overrun_count;
        delay(1);
        st = imu_drv_.readRegs(Bno055Uart::REG_MAG_DATA_X_LSB, buf, sizeof(buf));
    }
    if (st != Bno055Uart::Status::OK) {
        return;
    }

    ++imu_sample_idx_;
    if ((imu_sample_idx_ % 50) == 0) {
        uint8_t c = 0;
        if (imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &c, 1) == Bno055Uart::Status::OK) {
            state_.imu.calib_raw = c;
            state_.imu.calib_sys = (c >> 6) & 0x03;
            state_.imu.calib_gyro = (c >> 4) & 0x03;
            state_.imu.calib_accel = (c >> 2) & 0x03;
            state_.imu.calib_mag = c & 0x03;
        }
    }

    const float mx = readI16(buf + 0) / 16.0f;
    const float my = readI16(buf + 2) / 16.0f;
    const float mz = readI16(buf + 4) / 16.0f;
    state_.imu.mag_x_ut = mx;
    state_.imu.mag_y_ut = my;
    state_.imu.mag_z_ut = mz;
    state_.imu.mag_norm_ut = sqrtf(mx * mx + my * my + mz * mz);

    state_.imu.gyro_x_dps = readI16(buf + 6) / 16.0f;
    state_.imu.gyro_y_dps = readI16(buf + 8) / 16.0f;
    state_.imu.gyro_z_dps = readI16(buf + 10) / 16.0f;

    state_.imu.qw = readI16(buf + 18) / 16384.0f;
    state_.imu.qx = readI16(buf + 20) / 16384.0f;
    state_.imu.qy = readI16(buf + 22) / 16384.0f;
    state_.imu.qz = readI16(buf + 24) / 16384.0f;

    quatToEulerDeg(state_.imu.qw, state_.imu.qx, state_.imu.qy, state_.imu.qz,
                   state_.imu.roll_deg, state_.imu.pitch_deg, state_.imu.yaw_deg);
    state_.imu.timestamp_ms = millis();
    state_.imu.valid = true;
}

void SensorHub::updateBaro() {
    float t = 0.0f;
    float p = 0.0f;
    baro_drv_.readSample(t, p);

    state_.baro.temp_c = t;
    state_.baro.pressure_hpa = p;
    state_.baro.raw_altitude_m = 44330.0f * (1.0f - powf(p / ref_pressure_hpa_, 0.190295f));
    state_.baro.altitude_m += BARO_EMA_ALPHA * (state_.baro.raw_altitude_m - state_.baro.altitude_m);
    state_.baro.timestamp_ms = millis();
    state_.baro.valid = true;
}

void SensorHub::updatePower() {
    uint32_t batt_raw_sum = 0;
    uint32_t batt_mv_sum = 0;
    uint32_t curr_mv_sum = 0;
    constexpr int kSamples = 16;
    for (int i = 0; i < kSamples; ++i) {
        batt_raw_sum += analogRead(board_v3::PIN_BATT_ADC);
        batt_mv_sum += analogReadMilliVolts(board_v3::PIN_BATT_ADC);
        curr_mv_sum += analogReadMilliVolts(board_v3::PIN_CURR_ADC);
    }

    const float v_adc = static_cast<float>(batt_mv_sum) / (kSamples * 1000.0f);
    state_.power.batt_raw_adc = static_cast<uint16_t>(batt_raw_sum / kSamples);
    state_.power.batt_adc_v = v_adc;
    state_.power.batt_v = v_adc * board_v3::BATT_DIVIDER_RATIO;
    state_.power.curr_sensor_v = static_cast<float>(curr_mv_sum) / (kSamples * 1000.0f);
    state_.power.curr_a = state_.power.curr_sensor_v / board_v3::CURR_SENSE_V_PER_A;
    state_.power.on_battery = (state_.power.batt_v > 2.0f);
    state_.power.timestamp_ms = millis();
    state_.power.valid = true;
}

void SensorHub::quatToEulerDeg(float qw, float qx, float qy, float qz,
                               float &roll_deg, float &pitch_deg, float &yaw_deg) {
    const float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    const float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    roll_deg = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG_F;

    const float sinp = 2.0f * (qw * qy - qz * qx);
    if (fabsf(sinp) >= 1.0f) {
        pitch_deg = copysignf(90.0f, sinp);
    } else {
        pitch_deg = asinf(sinp) * RAD_TO_DEG_F;
    }

    const float siny_cosp = 2.0f * (qw * qz + qx * qy);
    const float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    yaw_deg = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG_F;
}

void SensorHub::printReport(Stream &out) const {
    out.println("=== SENSORS_REPORT ===");
    out.printf("[IMU]   valid=%s mode=%s R/P/Y=(%.1f, %.1f, %.1f) deg gyro=(%.2f, %.2f, %.2f) dps mag=(%.1f, %.1f, %.1f) uT |B|=%.1f calib=%u/%u/%u/%u overruns=%lu\n",
               state_.imu.valid ? "YES" : "NO",
               state_.imu.using_mag ? "NDOF" : "IMU",
               state_.imu.roll_deg, state_.imu.pitch_deg, state_.imu.yaw_deg,
               state_.imu.gyro_x_dps, state_.imu.gyro_y_dps, state_.imu.gyro_z_dps,
               state_.imu.mag_x_ut, state_.imu.mag_y_ut, state_.imu.mag_z_ut, state_.imu.mag_norm_ut,
               state_.imu.calib_sys, state_.imu.calib_gyro, state_.imu.calib_accel, state_.imu.calib_mag,
               static_cast<unsigned long>(state_.imu.overrun_count));
    out.printf("[BARO]  valid=%s P=%.2f hPa T=%.2f C rel_alt=%.2f m (raw=%.2f m, ref=%.2f hPa)\n",
               state_.baro.valid ? "YES" : "NO",
               state_.baro.pressure_hpa, state_.baro.temp_c,
               state_.baro.altitude_m, state_.baro.raw_altitude_m, ref_pressure_hpa_);
    out.printf("[POWER] valid=%s batt=%.2f V (v_adc=%.3f V, raw_adc=%u) curr_sense=%.3f V source=%s\n",
               state_.power.valid ? "YES" : "NO",
               state_.power.batt_v, state_.power.batt_adc_v,
               static_cast<unsigned>(state_.power.batt_raw_adc),
               state_.power.curr_sensor_v,
               state_.power.on_battery ? "BATTERY" : "USB_ONLY");
    out.printf("[GPS]   detected=%s fix=%s sats=%u qual=%u bytes_rx=%lu nmea_ok=%lu baud=%lu swapped=%s lat=%.6f lon=%.6f alt=%.1f m last=\"%s\"\n",
               state_.gps.detected ? "YES" : "NO",
               state_.gps.has_fix ? "YES" : "NO",
               state_.gps.satellites, state_.gps.fix_quality,
               static_cast<unsigned long>(state_.gps.bytes_rx),
               static_cast<unsigned long>(state_.gps.sentences_ok),
               static_cast<unsigned long>(state_.gps.baud),
               state_.gps.pins_swapped ? "YES" : "NO",
               state_.gps.lat_deg, state_.gps.lon_deg, state_.gps.altitude_m,
               state_.gps.last_sentence);
    out.println("=== SENSORS_REPORT_END ===");
}
