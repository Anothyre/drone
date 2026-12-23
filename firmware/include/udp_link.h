#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <WiFiUdp.h>
#include <stdint.h>

/**
 * Decoded groundstation control snapshot matching groundstation/boden.py.
 * Roll/pitch/yaw are normalized to [-1.0, 1.0]; throttle is [0.0, 1.0].
 */
struct RcCommand {
    bool link_alive = false;
    uint16_t seq = 0;
    uint32_t packet_ts_ms = 0;
    uint32_t last_rx_ms = 0;
    float roll = 0.0f;       // Wire field 'x'
    float pitch = 0.0f;      // Wire field 'y'
    float throttle = 0.0f;   // Wire field 'z'
    float yaw = 0.0f;        // Wire field 'yaw'
    uint8_t event = 0;       // Wire field 'mode'
    uint8_t last_nonzero_event = 0;
    uint16_t rx_pps = 0;
    uint32_t rx_ok = 0;
    uint32_t rx_bad_len = 0;
    uint32_t rx_bad_magic = 0;
    uint32_t rx_bad_crc = 0;
};

/**
 * Live PID / limit tuning update received via 48-byte UDP "TUNE" packet on port 14550.
 */
struct PidTuneCommand {
    uint16_t seq = 0;
    float kp_angle = 4.5f;
    float rp_kp = 0.0010f;
    float rp_ki = 0.0006f;
    float rp_kd = 0.000045f;
    float rp_d_cutoff_hz = 20.0f;
    float yaw_kp = 0.0030f;
    float yaw_ki = 0.0015f;
    float max_angle_deg = 25.0f;
    float max_throttle = 0.72f;
    float idle_spin = 0.05f;
};

/**
 * Non-blocking UDP control uplink (port 14550, 29 B) and telemetry downlink (port 14551, 80 B).
 * Uses CRC-16-IBM on both directions and enforces a link-loss failsafe timeout on the uplink.
 */
class UdpLink {
public:
    static constexpr uint32_t MAGIC = 0x44524F4EUL;        // "DRON" (uplink)
    static constexpr size_t PACKET_SIZE = 29;
    static constexpr uint32_t TELEM_MAGIC = 0x54454C4DUL;  // "TELM" (downlink)
    static constexpr size_t TELEM_PACKET_SIZE = 80;
    static constexpr uint32_t TUNE_MAGIC = 0x54554E45UL;   // "TUNE" (live PID uplink)
    static constexpr size_t TUNE_PACKET_SIZE = 48;

    // Packed 80-byte binary telemetry packet: <I H I 4f 3f 3f 4f 4H B B H H
    struct __attribute__((packed)) TelemetryPacketWire {
        uint32_t magic;
        uint16_t seq;
        uint32_t timestamp_ms;
        float qw;
        float qx;
        float qy;
        float qz;
        float gx_dps;
        float gy_dps;
        float gz_dps;
        float roll_deg;
        float pitch_deg;
        float yaw_deg;
        float baro_alt_m;
        float baro_temp_c;
        float batt_v;
        float curr_a;
        uint16_t motor_us[4];
        uint8_t state;      // 0=DISARMED, 1=ARMED, 2=CALIBRATING, 3=FAILSAFE
        uint8_t flags;      // b0:imu_ok b1:baro_ok b2:rc_alive b3:on_batt b4:gps_fix b5:wifi_on b6:ndof_mode
        uint16_t rc_rx_pps;
        uint16_t crc16;     // CRC-16-IBM over all 80 bytes with crc16 field zeroed
    };
    static_assert(sizeof(TelemetryPacketWire) == TELEM_PACKET_SIZE, "telemetry_packet_t must be 80 bytes");

    explicit UdpLink(uint32_t timeout_ms = 500) : timeout_ms_(timeout_ms) {}

    bool begin(uint16_t port);
    void stop();
    void poll();
    bool consumeTune(PidTuneCommand &out);
    bool sendTelemetry(uint16_t telem_port, const TelemetryPacketWire &pkt_in);

    const RcCommand &command() const { return cmd_; }
    bool isListening() const { return listening_; }
    bool isLinkAlive() const { return cmd_.link_alive; }
    bool hasPeer() const { return has_peer_; }
    uint32_t txCount() const { return tx_ok_; }

    void printStatus(Stream &out) const;

    static uint16_t crc16Ibm(const uint8_t *data, size_t len);

private:
    struct __attribute__((packed)) ControlPacketWire {
        uint32_t magic;
        uint16_t seq;
        uint32_t timestamp_ms;
        float x;
        float y;
        float z;
        float yaw;
        uint8_t mode;
        uint16_t crc16;
    };
    static_assert(sizeof(ControlPacketWire) == PACKET_SIZE, "control_packet_t must be 29 bytes");

    // Packed 48-byte binary live-tuning packet: <I H 10f H
    struct __attribute__((packed)) TunePacketWire {
        uint32_t magic;
        uint16_t seq;
        float kp_angle;
        float rp_kp;
        float rp_ki;
        float rp_kd;
        float rp_d_cutoff_hz;
        float yaw_kp;
        float yaw_ki;
        float max_angle_deg;
        float max_throttle;
        float idle_spin;
        uint16_t crc16;
    };
    static_assert(sizeof(TunePacketWire) == TUNE_PACKET_SIZE, "tune_packet_t must be 48 bytes");

    static float clampf(float val, float lo, float hi);
    void clearSticks();

    WiFiUDP udp_;
    uint32_t timeout_ms_ = 500;
    uint16_t port_ = 0;
    bool listening_ = false;
    bool has_peer_ = false;
    IPAddress peer_ip_{};
    uint16_t tx_seq_ = 0;
    uint32_t tx_ok_ = 0;
    uint32_t pps_window_ms_ = 0;
    uint16_t pps_counter_ = 0;
    RcCommand cmd_{};
    bool tune_pending_ = false;
    uint16_t last_tune_seq_ = 0xFFFF;
    PidTuneCommand tune_{};
};
