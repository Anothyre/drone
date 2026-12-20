#include "udp_link.h"

#include <math.h>
#include <string.h>

float UdpLink::clampf(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

uint16_t UdpLink::crc16Ibm(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; ++b) {
            if (crc & 0x0001U) {
                crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001U);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

void UdpLink::clearSticks() {
    cmd_.roll = 0.0f;
    cmd_.pitch = 0.0f;
    cmd_.throttle = 0.0f;
    cmd_.yaw = 0.0f;
    cmd_.event = 0;
}

bool UdpLink::begin(uint16_t port) {
    stop();
    port_ = port;
    pps_window_ms_ = millis();
    pps_counter_ = 0;
    cmd_.rx_pps = 0;
    listening_ = (udp_.begin(port) != 0);
    return listening_;
}

void UdpLink::stop() {
    if (listening_) {
        udp_.stop();
        listening_ = false;
    }
    has_peer_ = false;
    cmd_.link_alive = false;
    cmd_.rx_pps = 0;
    pps_counter_ = 0;
    clearSticks();
}

void UdpLink::poll() {
    if (!listening_) {
        return;
    }

    const uint32_t now_ms = millis();
    int pkt_len = 0;
    while ((pkt_len = udp_.parsePacket()) > 0) {
        uint8_t raw[64] = {};
        const size_t to_read = (static_cast<size_t>(pkt_len) < sizeof(raw)) ? static_cast<size_t>(pkt_len) : sizeof(raw);
        const int n = udp_.read(raw, to_read);
        if (pkt_len != static_cast<int>(PACKET_SIZE) || n != static_cast<int>(PACKET_SIZE)) {
            ++cmd_.rx_bad_len;
            continue;
        }

        ControlPacketWire wire{};
        memcpy(&wire, raw, PACKET_SIZE);
        if (wire.magic != MAGIC) {
            ++cmd_.rx_bad_magic;
            continue;
        }

        // Match groundstation/boden.py: compute CRC-16 over the 29-byte packet with CRC field zeroed.
        uint8_t crc_buf[PACKET_SIZE] = {};
        memcpy(crc_buf, raw, PACKET_SIZE);
        crc_buf[27] = 0;
        crc_buf[28] = 0;
        const uint16_t expected_crc = crc16Ibm(crc_buf, PACKET_SIZE);
        if (wire.crc16 != expected_crc) {
            ++cmd_.rx_bad_crc;
            continue;
        }

        if (!isfinite(wire.x) || !isfinite(wire.y) || !isfinite(wire.z) || !isfinite(wire.yaw)) {
            ++cmd_.rx_bad_crc;
            continue;
        }

        peer_ip_ = udp_.remoteIP();
        has_peer_ = true;

        cmd_.seq = wire.seq;
        cmd_.packet_ts_ms = wire.timestamp_ms;
        cmd_.roll = clampf(wire.x, -1.0f, 1.0f);
        cmd_.pitch = clampf(wire.y, -1.0f, 1.0f);
        cmd_.throttle = clampf(wire.z, 0.0f, 1.0f);
        cmd_.yaw = clampf(wire.yaw, -1.0f, 1.0f);
        cmd_.event = wire.mode;
        if (wire.mode != 0) {
            cmd_.last_nonzero_event = wire.mode;
        }
        cmd_.last_rx_ms = now_ms;
        cmd_.link_alive = true;
        ++cmd_.rx_ok;
        ++pps_counter_;
    }

    if (now_ms - pps_window_ms_ >= 1000) {
        cmd_.rx_pps = pps_counter_;
        pps_counter_ = 0;
        pps_window_ms_ = now_ms;
    }

    if (cmd_.link_alive && (now_ms - cmd_.last_rx_ms >= timeout_ms_)) {
        cmd_.link_alive = false;
        cmd_.rx_pps = 0;
        clearSticks();
    }
}

bool UdpLink::sendTelemetry(uint16_t telem_port, const TelemetryPacketWire &pkt_in) {
    if (!listening_ || !has_peer_) {
        return false;
    }

    TelemetryPacketWire pkt = pkt_in;
    pkt.magic = TELEM_MAGIC;
    pkt.seq = tx_seq_++;
    pkt.crc16 = 0;

    uint8_t raw[TELEM_PACKET_SIZE] = {};
    memcpy(raw, &pkt, TELEM_PACKET_SIZE);
    pkt.crc16 = crc16Ibm(raw, TELEM_PACKET_SIZE);
    memcpy(raw + TELEM_PACKET_SIZE - 2, &pkt.crc16, 2);

    if (udp_.beginPacket(peer_ip_, telem_port) == 0) {
        return false;
    }
    const size_t written = udp_.write(raw, TELEM_PACKET_SIZE);
    if (written != TELEM_PACKET_SIZE || udp_.endPacket() == 0) {
        return false;
    }
    ++tx_ok_;
    return true;
}

void UdpLink::printStatus(Stream &out) const {
    out.printf("[RC]    listening=%s port=%u link=%s pps=%u tx=%lu seq=%u R/P/T/Y=(%.2f, %.2f, %.2f, %.2f) evt=%u last_evt=%u ok=%lu bad_crc=%lu bad_magic=%lu bad_len=%lu\n",
               listening_ ? "YES" : "NO",
               static_cast<unsigned>(port_),
               cmd_.link_alive ? "UP" : "DOWN",
               static_cast<unsigned>(cmd_.rx_pps),
               static_cast<unsigned long>(tx_ok_),
               static_cast<unsigned>(cmd_.seq),
               cmd_.roll, cmd_.pitch, cmd_.throttle, cmd_.yaw,
               static_cast<unsigned>(cmd_.event),
               static_cast<unsigned>(cmd_.last_nonzero_event),
               static_cast<unsigned long>(cmd_.rx_ok),
               static_cast<unsigned long>(cmd_.rx_bad_crc),
               static_cast<unsigned long>(cmd_.rx_bad_magic),
               static_cast<unsigned long>(cmd_.rx_bad_len));
}
