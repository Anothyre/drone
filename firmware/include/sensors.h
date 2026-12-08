#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <stdint.h>

#include "bno055_uart.h"
#include "dps368.h"
#include "gps_nmea.h"

/**
 * Clean orientation & angular-rate snapshot ready for flight-control loops.
 * Roll, pitch, and yaw are derived from the unit quaternion (degrees).
 */
struct ImuData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    float qw = 1.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
    float gyro_x_dps = 0.0f;
    float gyro_y_dps = 0.0f;
    float gyro_z_dps = 0.0f;
    float mag_x_ut = 0.0f;
    float mag_y_ut = 0.0f;
    float mag_z_ut = 0.0f;
    float mag_norm_ut = 0.0f;
    uint8_t calib_sys = 0;
    uint8_t calib_gyro = 0;
    uint8_t calib_accel = 0;
    uint8_t calib_mag = 0;
    uint8_t calib_raw = 0;
    uint32_t overrun_count = 0;
    bool using_mag = false;
};

/**
 * Barometric pressure, temperature, and tare-referenced relative altitude.
 */
struct BaroData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    float pressure_hpa = 0.0f;
    float temp_c = 0.0f;
    float raw_altitude_m = 0.0f;
    float altitude_m = 0.0f; // EMA-filtered height relative to tare (m).
};

/**
 * 4S battery voltage and INA195 current-sense voltage from ADC1.
 */
struct PowerData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    uint16_t batt_raw_adc = 0;
    float batt_adc_v = 0.0f;
    float batt_v = 0.0f;
    float curr_sensor_v = 0.0f;
    float curr_a = 0.0f;
    bool on_battery = false; // True when batt_v > 2.0 V (vs. USB-only).
};

/**
 * Unified snapshot of all onboard V3 sensors.
 */
struct SensorSnapshot {
    ImuData imu;
    BaroData baro;
    PowerData power;
    GpsData gps;
};

/**
 * Hardware-abstracted sensor manager for the ESP32-S3 flight controller.
 * Keeps UART/SPI/ADC timing and bus recovery isolated from control algorithms.
 */
class SensorHub {
public:
    bool begin();
    void update();

    const ImuData &imu() const { return state_.imu; }
    const BaroData &baro() const { return state_.baro; }
    const PowerData &power() const { return state_.power; }
    const GpsData &gps() const { return state_.gps; }
    SensorSnapshot snapshot() const { return state_; }

    bool setImuUseMag(bool enable_mag);
    bool reinitImu();
    void tareAltitude();
    void refreshPower() { updatePower(); }
    void printReport(Stream &out) const;

private:
    bool initBaro();
    bool initImu(bool enable_mag);
    void initAdc();
    void updateImu();
    void updateBaro();
    void updatePower();
    static void quatToEulerDeg(float qw, float qx, float qy, float qz,
                               float &roll_deg, float &pitch_deg, float &yaw_deg);

    SPIClass fspi_{FSPI};
    Dps368Spi baro_drv_;
    Bno055Uart imu_drv_;
    GpsNmea gps_drv_;

    SensorSnapshot state_{};
    bool baro_ready_ = false;
    bool imu_ready_ = false;
    float ref_pressure_hpa_ = 1013.25f;

    uint32_t next_imu_us_ = 0;
    uint32_t next_baro_ms_ = 0;
    uint32_t next_power_ms_ = 0;
    uint32_t imu_sample_idx_ = 0;
};
