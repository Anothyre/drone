#include "gps_nmea.h"

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

namespace {

int hexNibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

}  // namespace

void GpsNmea::begin(HardwareSerial &serial, uint8_t board_tx_pin, uint8_t board_rx_pin, uint32_t baud) {
    serial_ = &serial;
    board_tx_pin_ = board_tx_pin;
    board_rx_pin_ = board_rx_pin;
    probe_step_ = 0;
    line_len_ = 0;
    data_ = GpsData{};

    // Start with native V3 PCB routing (ESP RX=board_rx_pin, ESP TX=board_tx_pin).
    attachConfig(false, baud);
}

void GpsNmea::attachConfig(bool swapped, uint32_t baud) {
    serial_->end();
    serial_->setRxBufferSize(512);
    const uint8_t rx_pin = swapped ? board_tx_pin_ : board_rx_pin_;
    const uint8_t tx_pin = swapped ? board_rx_pin_ : board_tx_pin_;
    data_.pins_swapped = swapped;
    data_.baud = baud;
    line_len_ = 0;
    last_switch_ms_ = millis();
    serial_->begin(baud, SERIAL_8N1, rx_pin, tx_pin);
    while (serial_->available() > 0) {
        (void)serial_->read();
    }
}

void GpsNmea::poll() {
    if (!serial_) {
        return;
    }

    while (serial_->available() > 0) {
        const int ch = serial_->read();
        if (ch < 0) {
            break;
        }
        ++data_.bytes_rx;
        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            if (line_len_ > 0) {
                line_buf_[line_len_] = '\0';
                processLine(line_buf_);
                line_len_ = 0;
            }
            continue;
        }
        if (line_len_ < sizeof(line_buf_) - 1) {
            line_buf_[line_len_++] = static_cast<char>(ch);
        } else {
            line_len_ = 0;
        }
    }

    // If no valid NMEA sentence arrived yet, cycle through (normal/swapped x 9600/38400) every 2.0 s.
    if (data_.sentences_ok == 0 && probe_step_ < 3 && (millis() - last_switch_ms_ >= 2000)) {
        ++probe_step_;
        const bool next_swapped = (probe_step_ % 2 == 1);
        const uint32_t next_baud = (probe_step_ < 2) ? 9600 : 38400;
        attachConfig(next_swapped, next_baud);
    }
}

bool GpsNmea::verifyChecksum(const char *sentence) {
    if (!sentence || sentence[0] != '$') {
        return false;
    }
    uint8_t xor_sum = 0;
    size_t i = 1;
    while (sentence[i] != '\0' && sentence[i] != '*') {
        xor_sum ^= static_cast<uint8_t>(sentence[i]);
        ++i;
    }
    if (sentence[i] != '*') {
        return false;
    }
    const int hi = hexNibble(sentence[i + 1]);
    const int lo = hexNibble(sentence[i + 2]);
    if (hi < 0 || lo < 0) {
        return false;
    }
    return xor_sum == static_cast<uint8_t>((hi << 4) | lo);
}

int GpsNmea::splitCommaFields(char *str, char **fields, int max_fields) {
    int count = 0;
    if (max_fields <= 0) {
        return 0;
    }
    fields[count++] = str;
    for (char *p = str; *p != '\0'; ++p) {
        if (*p == '*') {
            *p = '\0';
            break;
        }
        if (*p == ',' && count < max_fields) {
            *p = '\0';
            fields[count++] = p + 1;
        }
    }
    return count;
}

double GpsNmea::parseNmeaCoord(const char *val, const char *hemi) {
    if (!val || val[0] == '\0') {
        return 0.0;
    }
    const double raw = atof(val);
    const int deg = static_cast<int>(raw / 100.0);
    const double minutes = raw - static_cast<double>(deg) * 100.0;
    double decimal = static_cast<double>(deg) + minutes / 60.0;
    if (hemi && (hemi[0] == 'S' || hemi[0] == 'W')) {
        decimal = -decimal;
    }
    return decimal;
}

void GpsNmea::processLine(char *line) {
    if (!verifyChecksum(line)) {
        return;
    }

    strncpy(data_.last_sentence, line, sizeof(data_.last_sentence) - 1);
    data_.last_sentence[sizeof(data_.last_sentence) - 1] = '\0';
    data_.detected = true;
    data_.timestamp_ms = millis();
    ++data_.sentences_ok;

    char *fields[20] = {};
    const int count = splitCommaFields(line, fields, 20);
    if (count < 2 || strlen(fields[0]) < 6) {
        return;
    }

    const char *type = fields[0] + 3;  // Skip "$GP" / "$GN" talker prefix.
    if (strcmp(type, "GGA") == 0) {
        parseGga(fields, count);
    } else if (strcmp(type, "RMC") == 0) {
        parseRmc(fields, count);
    }
}

void GpsNmea::parseGga(char **fields, int count) {
    if (count <= 9) {
        return;
    }
    data_.fix_quality = static_cast<uint8_t>(atoi(fields[6]));
    data_.satellites = static_cast<uint8_t>(atoi(fields[7]));
    if (fields[9][0] != '\0') {
        data_.altitude_m = static_cast<float>(atof(fields[9]));
    }
    if (data_.fix_quality > 0) {
        data_.has_fix = true;
    }
}

void GpsNmea::parseRmc(char **fields, int count) {
    if (count <= 7) {
        return;
    }
    const bool valid = (fields[2][0] == 'A');
    data_.has_fix = valid || (data_.fix_quality > 0);
    if (valid) {
        data_.lat_deg = parseNmeaCoord(fields[3], fields[4]);
        data_.lon_deg = parseNmeaCoord(fields[5], fields[6]);
        if (fields[7][0] != '\0') {
            data_.speed_knots = static_cast<float>(atof(fields[7]));
        }
    }
}
