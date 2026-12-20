#include "bno055_uart.h"

#include <Arduino.h>

void Bno055Uart::begin(HardwareSerial &serial, uint8_t rx_pin, uint8_t tx_pin, uint8_t reset_pin, uint32_t baud) {
    serial_ = &serial;
    rx_pin_ = rx_pin;
    tx_pin_ = tx_pin;
    reset_pin_ = reset_pin;
    baud_ = baud;

    pinMode(reset_pin_, OUTPUT);
    digitalWrite(reset_pin_, HIGH);

    // Detach ROM/UART0 console driver if active on GPIO43/44, and keep RX pulled up.
    if (serial_ != &Serial0) {
        Serial0.end();
    }
    pinMode(rx_pin_, INPUT_PULLUP);
    pinMode(tx_pin_, OUTPUT);
    digitalWrite(tx_pin_, HIGH);

    serial_->end();
    serial_->setRxBufferSize(256);
    serial_->begin(baud_, SERIAL_8N1, rx_pin_, tx_pin_);
    drainRx();
}

void Bno055Uart::drainRx() {
    while (serial_->available() > 0) {
        (void)serial_->read();
    }
}

bool Bno055Uart::readBytesTimeout(uint8_t *dst, size_t len, uint32_t timeout_ms) {
    size_t got = 0;
    const uint32_t t0 = millis();
    while (got < len) {
        const int avail = serial_->available();
        if (avail > 0) {
            const size_t to_read = min(len - got, static_cast<size_t>(avail));
            got += serial_->readBytes(dst + got, to_read);
        } else {
            if (millis() - t0 >= timeout_ms) {
                return false;
            }
            delayMicroseconds(200);
        }
    }
    return true;
}

void Bno055Uart::hardReset(uint32_t low_ms, uint32_t boot_wait_ms, bool tx_low) {
    if (tx_low) {
        serial_->end();
        pinMode(tx_pin_, OUTPUT);
        digitalWrite(tx_pin_, LOW);
        delay(2);
    }
    digitalWrite(reset_pin_, LOW);
    delay(low_ms);
    digitalWrite(reset_pin_, HIGH);
    if (tx_low) {
        delay(5);
        digitalWrite(tx_pin_, HIGH);
        serial_->setRxBufferSize(256);
        serial_->begin(baud_, SERIAL_8N1, rx_pin_, tx_pin_);
    }
    delay(boot_wait_ms);
    drainRx();
}

Bno055Uart::Status Bno055Uart::writeReg(uint8_t reg, uint8_t val, uint8_t *raw_status, uint32_t timeout_ms) {
    const uint8_t req[5] = {0xAA, 0x00, reg, 0x01, val};
    for (int attempt = 0; attempt < 3; ++attempt) {
        drainRx();
        serial_->write(req, sizeof(req));
        serial_->flush();

        uint8_t hdr[2] = {};
        if (!readBytesTimeout(hdr, sizeof(hdr), timeout_ms)) {
            return Status::ERR_TIMEOUT;
        }
        if (hdr[0] != 0xEE) {
            return Status::ERR_BAD_HEADER;
        }
        if (raw_status) {
            *raw_status = hdr[1];
        }
        if (hdr[1] == 0x01) {
            return Status::OK;
        }
        if (hdr[1] != 0x07) {
            return Status::ERR_WRITE_FAIL;
        }
        delay(2);
    }
    return Status::ERR_BUS_OVERRUN;
}

Bno055Uart::Status Bno055Uart::readRegs(uint8_t reg, uint8_t *buf, uint8_t len, uint8_t *raw_status, uint32_t timeout_ms) {
    drainRx();
    const uint8_t req[4] = {0xAA, 0x01, reg, len};
    serial_->write(req, sizeof(req));
    serial_->flush();

    uint8_t hdr[2] = {};
    if (!readBytesTimeout(hdr, sizeof(hdr), timeout_ms)) {
        return Status::ERR_TIMEOUT;
    }
    if (hdr[0] == 0xEE) {
        if (raw_status) {
            *raw_status = hdr[1];
        }
        return (hdr[1] == 0x07) ? Status::ERR_BUS_OVERRUN : Status::ERR_OTHER_STATUS;
    }
    if (hdr[0] != 0xBB || hdr[1] != len) {
        if (raw_status) {
            *raw_status = hdr[0];
        }
        drainRx();
        return Status::ERR_BAD_HEADER;
    }
    if (!readBytesTimeout(buf, len, timeout_ms)) {
        return Status::ERR_TIMEOUT;
    }
    return Status::OK;
}

Bno055Uart::Status Bno055Uart::setAxisRemap(uint8_t map_config, uint8_t map_sign) {
    Status st = writeReg(REG_PAGE_ID, 0x00);
    if (st != Status::OK) return st;

    st = writeReg(REG_OPR_MODE, OPR_MODE_CONFIG);
    if (st != Status::OK) return st;
    delay(25);

    st = writeReg(REG_AXIS_MAP_CONFIG, map_config);
    if (st != Status::OK) return st;
    delay(5);

    st = writeReg(REG_AXIS_MAP_SIGN, map_sign);
    if (st != Status::OK) return st;
    delay(10);
    return Status::OK;
}

Bno055Uart::Status Bno055Uart::configureMode(uint8_t opr_mode) {
    Status st = writeReg(REG_PAGE_ID, 0x00);
    if (st != Status::OK) return st;

    st = writeReg(REG_OPR_MODE, OPR_MODE_CONFIG);
    if (st != Status::OK) return st;
    delay(25);

    st = writeReg(REG_PWR_MODE, PWR_MODE_NORMAL);
    if (st != Status::OK) return st;
    delay(10);

    st = writeReg(REG_OPR_MODE, opr_mode);
    if (st != Status::OK) return st;
    delay(100);
    return Status::OK;
}
