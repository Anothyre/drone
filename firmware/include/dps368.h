#pragma once

#include <SPI.h>
#include <stdint.h>

// Minimal Infineon DPS368 4-wire SPI driver for Stage 0 verification.
class Dps368Spi {
public:
    bool begin(SPIClass &spi, uint8_t sck, uint8_t miso, uint8_t mosi, uint8_t cs);
    bool readSample(float &temp_c, float &pressure_hpa);

    uint8_t prodId() const { return prod_id_; }
    uint8_t coefSource() const { return coef_srce_; }

private:
    struct Calibration {
        int16_t c0 = 0;
        int16_t c1 = 0;
        int32_t c00 = 0;
        int32_t c10 = 0;
        int16_t c01 = 0;
        int16_t c11 = 0;
        int16_t c20 = 0;
        int16_t c21 = 0;
        int16_t c30 = 0;
    };

    uint8_t readReg(uint8_t reg);
    void readRegs(uint8_t start_reg, uint8_t *buf, size_t len);
    void writeReg(uint8_t reg, uint8_t val);
    static int32_t signExtend(uint32_t raw, uint8_t bits);

    SPIClass *spi_ = nullptr;
    uint8_t cs_ = 0;
    uint8_t prod_id_ = 0;
    uint8_t coef_srce_ = 0;
    Calibration cal_{};
};
