#pragma once

#include <HardwareSerial.h>
#include <stdint.h>

// Direct BNO055 UART driver (115200 8N1) with explicit error classification.
class Bno055Uart {
public:
    enum class Status : uint8_t {
        OK = 0,
        ERR_BUS_OVERRUN = 1,   // 0xEE 0x07
        ERR_WRITE_FAIL = 2,    // 0xEE != 0x01 on write
        ERR_OTHER_STATUS = 3,  // 0xEE status != 0x07 on read
        ERR_TIMEOUT = 4,
        ERR_BAD_HEADER = 5,
    };

    static constexpr uint8_t EXPECTED_CHIP_ID = 0xA0;
    static constexpr uint8_t REG_CHIP_ID = 0x00;
    static constexpr uint8_t REG_SW_REV_ID_LSB = 0x04;
    static constexpr uint8_t REG_PAGE_ID = 0x07;
    static constexpr uint8_t REG_ACC_DATA_X_LSB = 0x08;
    static constexpr uint8_t REG_MAG_DATA_X_LSB = 0x0E;
    static constexpr uint8_t REG_GYR_DATA_X_LSB = 0x14;
    static constexpr uint8_t REG_CALIB_STAT = 0x35;
    static constexpr uint8_t REG_SYS_STATUS = 0x39;
    static constexpr uint8_t REG_SYS_ERR = 0x3A;
    static constexpr uint8_t REG_OPR_MODE = 0x3D;
    static constexpr uint8_t REG_PWR_MODE = 0x3E;
    static constexpr uint8_t REG_SYS_TRIGGER = 0x3F;
    static constexpr uint8_t REG_AXIS_MAP_CONFIG = 0x41;
    static constexpr uint8_t REG_AXIS_MAP_SIGN = 0x42;

    static constexpr uint8_t PWR_MODE_NORMAL = 0x00;
    static constexpr uint8_t SYS_TRIGGER_RST_SYS = 0x20;
    static constexpr uint8_t OPR_MODE_CONFIG = 0x00;
    static constexpr uint8_t OPR_MODE_IMU = 0x08;
    static constexpr uint8_t OPR_MODE_NDOF = 0x0C;

    void begin(HardwareSerial &serial, uint8_t rx_pin, uint8_t tx_pin, uint8_t reset_pin, uint32_t baud = 115200);
    void hardReset(uint32_t low_ms = 30, uint32_t boot_wait_ms = 750, bool tx_low = false);

    Status readRegs(uint8_t reg, uint8_t *buf, uint8_t len, uint8_t *raw_status = nullptr, uint32_t timeout_ms = 50);
    Status writeReg(uint8_t reg, uint8_t val, uint8_t *raw_status = nullptr, uint32_t timeout_ms = 50);
    Status setAxisRemap(uint8_t map_config, uint8_t map_sign);
    Status configureMode(uint8_t opr_mode);

private:
    void drainRx();
    bool readBytesTimeout(uint8_t *dst, size_t len, uint32_t timeout_ms);

    HardwareSerial *serial_ = nullptr;
    uint8_t rx_pin_ = 0;
    uint8_t tx_pin_ = 0;
    uint8_t reset_pin_ = 0;
    uint32_t baud_ = 115200;
};
