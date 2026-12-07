#pragma once

#include <HardwareSerial.h>
#include <stdint.h>

/**
 * Snapshot of parsed GPS state in engineering units.
 * Designed for direct consumption by navigation/telemetry code.
 */
struct GpsData {
    bool detected = false;     // True once valid NMEA sentences arrive.
    bool has_fix = false;      // True when RMC='A' or GGA fix_quality > 0.
    uint32_t timestamp_ms = 0; // Last valid NMEA update time (millis).
    uint32_t sentences_ok = 0; // Total checksum-verified NMEA sentences.
    uint32_t bytes_rx = 0;     // Raw bytes received on GPS UART.
    uint8_t satellites = 0;    // Satellites in use (from GGA).
    uint8_t fix_quality = 0;   // GGA fix quality (0=none, 1=GPS, 2=DGPS).
    double lat_deg = 0.0;      // Decimal degrees (+N / -S).
    double lon_deg = 0.0;      // Decimal degrees (+E / -W).
    float altitude_m = 0.0f;   // Mean sea level altitude from GGA (m).
    float speed_knots = 0.0f;  // Ground speed from RMC (knots).
    uint32_t baud = 9600;      // Active GPS UART baud rate.
    bool pins_swapped = false; // False = native V3 routing (RX=GPIO18, TX=GPIO17).
    char last_sentence[96] = {};
};

/**
 * Non-blocking u-blox/NMEA UART parser with automatic RX/TX pin-swap and baud probe.
 */
class GpsNmea {
public:
    void begin(HardwareSerial &serial, uint8_t board_tx_pin, uint8_t board_rx_pin, uint32_t baud = 9600);
    void poll();

    const GpsData &data() const { return data_; }

private:
    void attachConfig(bool swapped, uint32_t baud);
    void processLine(char *line);
    void parseGga(char **fields, int count);
    void parseRmc(char **fields, int count);
    static bool verifyChecksum(const char *sentence);
    static int splitCommaFields(char *str, char **fields, int max_fields);
    static double parseNmeaCoord(const char *val, const char *hemi);

    HardwareSerial *serial_ = nullptr;
    uint8_t board_tx_pin_ = 0;
    uint8_t board_rx_pin_ = 0;
    uint32_t last_switch_ms_ = 0;
    uint8_t probe_step_ = 0;

    char line_buf_[120] = {};
    uint8_t line_len_ = 0;
    GpsData data_{};
};
