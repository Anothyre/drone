# Drone Wire Protocol (`v2`)

Single source of truth for the bidirectional binary UDP protocol between the ESP32-S3 flight controller (`TOP/GND Flight Controller V3`) and the Python ground station (`groundstation/boden.py`).

All packets are **little-endian**, **packed** (no padding), and protected with **CRC-16-IBM** (`init = 0xFFFF`, reflected polynomial `0xA001`) computed over the **entire packet** with the final 2-byte `crc16` field zeroed (`0x00, 0x00`).

---

## 1. Control Uplink (`boden.py` -> ESP32-S3)

- **Destination:** `192.168.4.1:14550` (default SoftAP IP; configurable via `--host` / `--port`)
- **Rate:** `50 Hz`
- **Size:** `29 bytes`
- **Struct format:** `<I H I f f f f B H`
- **Failsafe:** Firmware zeroes all sticks if no valid packet arrives for `500 ms`.
- **Event reliability:** Discrete events are repeated for `5` consecutive packets (`100 ms`). `ABORT_CMD (12)` preempts all other events immediately.

| Offset | Type | Field | Description |
|---:|---|---|---|
| 0 | `uint32` | `magic` | Fixed `0x44524F4E` (`"DRON"`) |
| 4 | `uint16` | `seq` | Wrapping sequence counter (`0..65535`) |
| 6 | `uint32` | `timestamp_ms` | Sender timestamp in ms (`uint32`) |
| 10 | `float32` | `x` | Roll `[-1.0, +1.0]` (finite) |
| 14 | `float32` | `y` | Pitch `[-1.0, +1.0]` (finite) |
| 18 | `float32` | `z` | Throttle `[0.0, 1.0]` (finite; software-capped by ground station) |
| 22 | `float32` | `yaw` | Yaw `[-1.0, +1.0]` (finite) |
| 26 | `uint8` | `mode` | Discrete event ID (table below) |
| 27 | `uint16` | `crc16` | CRC-16-IBM over all 29 bytes with bytes `[27:29] = 0` |

### Event IDs (`mode`)

| Value | Name | Meaning |
|---:|---|---|
| `0` | `EVENT_NONE` | No discrete event |
| `4` | `EVENT_ARM_CMD` | Arm motors (requires zero throttle) |
| `5` | `EVENT_TAKEOFF_CMD` | Takeoff command |
| `8` | `EVENT_STABILIZE_CMD` | Stabilize mode |
| `9` | `EVENT_ALT_HOLD_CMD` | Altitude hold mode |
| `12` | `EVENT_ABORT_CMD` | Instant kill / disarm |
| `14` | `EVENT_LAND_CMD` | Land command |

---

## 2. Telemetry Downlink (ESP32-S3 -> Ground Station)

- **Destination:** Sender IP of the last valid uplink packet, **UDP port `14551`**
- **Rate:** `50 Hz`
- **Size:** `80 bytes`
- **Struct format:** `<I H I 4f 3f 3f 4f 4H B B H H`

| Offset | Type | Field | Description |
|---:|---|---|---|
| 0 | `uint32` | `magic` | Fixed `0x54454C4D` (`"TELM"`) |
| 4 | `uint16` | `seq` | Wrapping telemetry sequence counter (`0..65535`) |
| 6 | `uint32` | `timestamp_ms` | Flight controller timestamp in ms (`uint32`) |
| 10 | `float32[4]` | `qw, qx, qy, qz` | Orientation quaternion |
| 26 | `float32[3]` | `gx_dps, gy_dps, gz_dps` | Gyroscope angular rates (`deg/s`) |
| 38 | `float32[3]` | `roll_deg, pitch_deg, yaw_deg` | Euler attitude angles (`deg`) |
| 50 | `float32[4]` | `baro_alt_m, baro_temp_c, batt_v, curr_a` | Barometer altitude (`m`), temp (`°C`), battery voltage (`V`), current (`A`) |
| 66 | `uint16[4]` | `m1_us, m2_us, m3_us, m4_us` | ESC PWM outputs (`1000..2000 µs`) |
| 74 | `uint8` | `state` | Flight controller state (table below) |
| 75 | `uint8` | `flags` | Subsystem status bitmask (table below) |
| 76 | `uint16` | `rc_rx_pps` | Valid uplink packets per second measured by ESP32 |
| 78 | `uint16` | `crc16` | CRC-16-IBM over all 80 bytes with bytes `[78:80] = 0` |

### Flight Controller States (`state`)

| Value | Name |
|---:|---|
| `0` | `DISARMED` |
| `1` | `ARMED` |
| `2` | `CALIBRATING` |
| `3` | `FAILSAFE` |

### Status Flags Bitmask (`flags`)

| Bit | Mask | Name | Meaning |
|---:|---|---|---|
| 0 | `0x01` | `imu_ok` | `BNO055` IMU healthy |
| 1 | `0x02` | `baro_ok` | `DPS368` barometer healthy |
| 2 | `0x04` | `rc_alive` | Uplink RC link alive (within timeout) |
| 3 | `0x08` | `on_batt` | Running on 4S LiPo battery |
| 4 | `0x10` | `gps_fix` | GPS fix acquired |
| 5 | `0x20` | `wifi_on` | Wi-Fi SoftAP active |
| 6 | `0x40` | `ndof_mode` | `BNO055` in NDOF mode (`0` = IMU mode) |

---

## 3. Live PID Tuning Uplink (Ground Station -> ESP32-S3)

- **Destination:** `192.168.4.1:14550` (same UDP port as control uplink; discriminated by packet length `48` bytes and magic `"TUNE"`)
- **Reliability:** Sent `3×` per click; firmware deduplicates by `seq`
- **Size:** `48 bytes`
- **Struct format:** `<I H 10f H`

| Offset | Type | Field | Clamped Range | Description |
|---:|---|---|---:|---|
| 0 | `uint32` | `magic` | `0x54554E45` | Fixed `"TUNE"` |
| 4 | `uint16` | `seq` | `0..65535` | Deduplication sequence counter |
| 6 | `float32` | `kp_angle` | `0.5 .. 12.0` | Outer Angle-P gain (`dps/deg`, roll & pitch) |
| 10 | `float32` | `rp_kp` | `0.0 .. 0.01` | Roll/Pitch rate `Kp` |
| 14 | `float32` | `rp_ki` | `0.0 .. 0.01` | Roll/Pitch rate `Ki` |
| 18 | `float32` | `rp_kd` | `0.0 .. 0.001` | Roll/Pitch rate `Kd` |
| 22 | `float32` | `rp_d_cutoff_hz` | `5.0 .. 45.0` | Roll/Pitch D-term LPF cutoff (`Hz`) |
| 26 | `float32` | `yaw_kp` | `0.0 .. 0.02` | Yaw rate `Kp` |
| 30 | `float32` | `yaw_ki` | `0.0 .. 0.02` | Yaw rate `Ki` |
| 34 | `float32` | `max_angle_deg` | `5.0 .. 45.0` | Outer loop angle limit (`deg`) |
| 38 | `float32` | `max_throttle` | `0.15 .. 0.72` | 4S thermal ceiling (normalized) |
| 42 | `float32` | `idle_spin` | `0.04 .. 0.15` | Active idle spin floor (normalized) |
| 46 | `uint16` | `crc16` | CRC-16-IBM | Over all 48 bytes with bytes `[46:48] = 0` |

---

## 4. Reference CRC-16-IBM

```python
def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF
```
