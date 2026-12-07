#include "dps368.h"

#include <Arduino.h>

namespace {
constexpr uint8_t REG_PSR_B2 = 0x00;
constexpr uint8_t REG_TMP_B2 = 0x03;
constexpr uint8_t REG_PRS_CFG = 0x06;
constexpr uint8_t REG_TMP_CFG = 0x07;
constexpr uint8_t REG_MEAS_CFG = 0x08;
constexpr uint8_t REG_CFG_REG = 0x09;
constexpr uint8_t REG_RESET = 0x0C;
constexpr uint8_t REG_PROD_ID = 0x0D;
constexpr uint8_t REG_COEF = 0x10;
constexpr uint8_t REG_COEF_SRCE = 0x28;

constexpr uint8_t EXPECTED_PROD_ID = 0x10;
constexpr uint8_t SOFT_RESET_CMD = 0x89;
constexpr float SCALE_8X = 7864320.0f;

SPISettings dpsSpiSettings() {
    return SPISettings(1000000, MSBFIRST, SPI_MODE3);
}
}  // namespace

int32_t Dps368Spi::signExtend(uint32_t raw, uint8_t bits) {
    const uint32_t sign_bit = 1UL << (bits - 1);
    if (raw & sign_bit) {
        raw |= (~0UL) << bits;
    }
    return static_cast<int32_t>(raw);
}

uint8_t Dps368Spi::readReg(uint8_t reg) {
    uint8_t val = 0;
    readRegs(reg, &val, 1);
    return val;
}

void Dps368Spi::readRegs(uint8_t start_reg, uint8_t *buf, size_t len) {
    spi_->beginTransaction(dpsSpiSettings());
    digitalWrite(cs_, LOW);
    spi_->transfer(start_reg | 0x80);
    for (size_t i = 0; i < len; ++i) {
        buf[i] = spi_->transfer(0x00);
    }
    digitalWrite(cs_, HIGH);
    spi_->endTransaction();
}

void Dps368Spi::writeReg(uint8_t reg, uint8_t val) {
    spi_->beginTransaction(dpsSpiSettings());
    digitalWrite(cs_, LOW);
    spi_->transfer(reg & 0x7F);
    spi_->transfer(val);
    digitalWrite(cs_, HIGH);
    spi_->endTransaction();
}

bool Dps368Spi::begin(SPIClass &spi, uint8_t sck, uint8_t miso, uint8_t mosi, uint8_t cs) {
    spi_ = &spi;
    cs_ = cs;

    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    spi_->begin(sck, miso, mosi, cs_);

    writeReg(REG_RESET, SOFT_RESET_CMD);
    delay(40);

    prod_id_ = readReg(REG_PROD_ID);
    if (prod_id_ != EXPECTED_PROD_ID) {
        return false;
    }

    // Wait until sensor and calibration coefficients are ready (MEAS_CFG bits 6 & 7).
    const uint32_t t0 = millis();
    while (millis() - t0 < 100) {
        const uint8_t meas = readReg(REG_MEAS_CFG);
        if ((meas & 0xC0) == 0xC0) {
            break;
        }
        delay(2);
    }

    uint8_t c[18] = {};
    readRegs(REG_COEF, c, sizeof(c));

    cal_.c0 = static_cast<int16_t>(signExtend((static_cast<uint32_t>(c[0]) << 4) | (c[1] >> 4), 12));
    cal_.c1 = static_cast<int16_t>(signExtend(((static_cast<uint32_t>(c[1]) & 0x0FU) << 8) | c[2], 12));
    cal_.c00 = signExtend((static_cast<uint32_t>(c[3]) << 12) | (static_cast<uint32_t>(c[4]) << 4) | (c[5] >> 4), 20);
    cal_.c10 = signExtend(((static_cast<uint32_t>(c[5]) & 0x0FU) << 16) | (static_cast<uint32_t>(c[6]) << 8) | c[7], 20);
    cal_.c01 = static_cast<int16_t>((static_cast<uint16_t>(c[8]) << 8) | c[9]);
    cal_.c11 = static_cast<int16_t>((static_cast<uint16_t>(c[10]) << 8) | c[11]);
    cal_.c20 = static_cast<int16_t>((static_cast<uint16_t>(c[12]) << 8) | c[13]);
    cal_.c21 = static_cast<int16_t>((static_cast<uint16_t>(c[14]) << 8) | c[15]);
    cal_.c30 = static_cast<int16_t>((static_cast<uint16_t>(c[16]) << 8) | c[17]);

    coef_srce_ = readReg(REG_COEF_SRCE);
    const uint8_t tmp_ext = (coef_srce_ & 0x80) ? 0x80 : 0x00;

    // 16 Hz measurement rate, 8x oversampling (no result bit-shift needed in CFG_REG).
    writeReg(REG_PRS_CFG, 0x43);
    writeReg(REG_TMP_CFG, tmp_ext | 0x43);
    writeReg(REG_CFG_REG, 0x00);
    writeReg(REG_MEAS_CFG, 0x07);  // Continuous background pressure & temperature

    delay(40);
    return true;
}

bool Dps368Spi::readSample(float &temp_c, float &pressure_hpa) {
    uint8_t raw[6] = {};
    readRegs(REG_PSR_B2, raw, sizeof(raw));

    const int32_t p_raw = signExtend(
        (static_cast<uint32_t>(raw[0]) << 16) | (static_cast<uint32_t>(raw[1]) << 8) | raw[2], 24);
    const int32_t t_raw = signExtend(
        (static_cast<uint32_t>(raw[3]) << 16) | (static_cast<uint32_t>(raw[4]) << 8) | raw[5], 24);

    const float t_sc = static_cast<float>(t_raw) / SCALE_8X;
    const float p_sc = static_cast<float>(p_raw) / SCALE_8X;

    temp_c = static_cast<float>(cal_.c0) * 0.5f + static_cast<float>(cal_.c1) * t_sc;

    const float p_pa = static_cast<float>(cal_.c00)
                     + p_sc * (static_cast<float>(cal_.c10) + p_sc * (static_cast<float>(cal_.c20) + p_sc * static_cast<float>(cal_.c30)))
                     + t_sc * static_cast<float>(cal_.c01)
                     + t_sc * p_sc * (static_cast<float>(cal_.c11) + p_sc * static_cast<float>(cal_.c21));

    pressure_hpa = p_pa / 100.0f;
    return true;
}
