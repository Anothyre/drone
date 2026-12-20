#pragma once

#include <stdint.h>

// Verified V3 PCB GPIO pinout (TOP/GND Flight Controller V3, ESP32-S3-MINI-1-N8).
namespace board_v3 {

// ESC PWM outputs via 74AHC1G125 5 V buffers (active-low ~OE tied to GND).
constexpr uint8_t PIN_MOTOR_1 = 1;
constexpr uint8_t PIN_MOTOR_2 = 2;
constexpr uint8_t PIN_MOTOR_3 = 3;
constexpr uint8_t PIN_MOTOR_4 = 4;
constexpr uint8_t MOTOR_PINS[4] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};

// Analog sensing (ADC1 works concurrently with Wi-Fi).
constexpr uint8_t PIN_BATT_ADC = 5;   // ADC1_CH4, 43k / 10k divider -> V_BATT = 5.3 * V_ADC
constexpr uint8_t PIN_CURR_ADC = 6;   // ADC1_CH5, INA195 100 V/V output
constexpr float BATT_DIVIDER_RATIO = 6.695f;  // Calibrated on V3 board: 15.80 V DMM / 2.360 V ADC (raw=2839); schematic nominal 43k/10k = 5.3f.
constexpr float CURR_SENSE_V_PER_A = 0.1f;  // INA195 (100 V/V) assuming 1 mOhm external shunt; calibrate under known load.

// BNO055 IMU (UART mode, shared UART0 pins on V3 PCB).
constexpr uint8_t PIN_IMU_RESET = 7;   // Active-low ~RESET
constexpr uint8_t PIN_IMU_TX = 43;     // ESP U0TXD -> BNO055 COM1 (RXD)
constexpr uint8_t PIN_IMU_RX = 44;     // ESP U0RXD <- BNO055 COM0 (TXD)
constexpr uint32_t IMU_UART_BAUD = 115200;
// On-chip BNO055 axis remap for V3 B.Cu upside-down mount (preset P7: X=-X, Y=+Y, Z=-Z, true PCB frame).
constexpr uint8_t IMU_AXIS_MAP_CONFIG = 0x24;
constexpr uint8_t IMU_AXIS_MAP_SIGN = 0x05;

// Groundstation Wi-Fi AP & UDP uplink/downlink (matches groundstation/boden.py).
constexpr const char *WIFI_AP_SSID = "Drone-V3-FC";
constexpr uint16_t UDP_CTRL_PORT = 14550;
constexpr uint16_t UDP_TELEM_PORT = 14551;
constexpr uint32_t RC_LINK_TIMEOUT_MS = 500;

// 7 discrete active-high status LEDs.
constexpr uint8_t PIN_LED_HEARTBEAT = 8;   // D13
constexpr uint8_t PIN_LED_ARMED = 9;       // D12
constexpr uint8_t PIN_LED_ERROR = 10;      // D11
constexpr uint8_t PIN_LED_GPS = 11;        // D10
constexpr uint8_t PIN_LED_BATT_LOW = 12;   // D9
constexpr uint8_t PIN_LED_SIGNAL = 13;     // D8
constexpr uint8_t PIN_LED_VIDEO = 14;      // D19
constexpr uint8_t LED_PINS[7] = {
    PIN_LED_HEARTBEAT,
    PIN_LED_ARMED,
    PIN_LED_ERROR,
    PIN_LED_GPS,
    PIN_LED_BATT_LOW,
    PIN_LED_SIGNAL,
    PIN_LED_VIDEO,
};
constexpr const char *LED_NAMES[7] = {
    "Heartbeat(D13/GPIO8)",
    "Armed(D12/GPIO9)",
    "Error(D11/GPIO10)",
    "GPS(D10/GPIO11)",
    "BattLow(D9/GPIO12)",
    "Signal(D8/GPIO13)",
    "Video(D19/GPIO14)",
};

// GPS UART (u-blox NEO-8M).
constexpr uint8_t PIN_GPS_TX = 17;
constexpr uint8_t PIN_GPS_RX = 18;

// Piezo buzzer driven by low-side NPN 2N2222A (active-high).
constexpr uint8_t PIN_BUZZER = 21;

// FSPI bus: DPS368 barometer + MicroSD J3 (keep J3 empty due to V3 erratum #1).
constexpr uint8_t PIN_BARO_CS = 34;
constexpr uint8_t PIN_SPI_MOSI = 35;
constexpr uint8_t PIN_SPI_SCK = 36;
constexpr uint8_t PIN_SPI_MISO = 37;
constexpr uint8_t PIN_SD_CS = 39;

}  // namespace board_v3
