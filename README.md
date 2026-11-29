# Custom ESP32-S3 Quadcopter Flight Controller (V2)

Clean V2 firmware and ground-station rewrite for the custom **TOP/GND Flight Controller V3** PCB (`ESP32-S3-MINI-1-N8`, 4S LiPo, Wi-Fi UDP control).

> **V1 Archive:** All original V1 firmware, self-written cascaded PID experiments, Simulink models, and October 2026 BNO055 diagnostic logs remain preserved intact on the [`v1-code-final`](../../tree/v1-code-final) and [`v1-imu-debug`](../../tree/v1-imu-debug) tags (as well as on branches `feature/Code` and `IMO-debug`).

---

## Repository Structure

| Path | Contents |
|---|---|
| [`KiCAD/Drone_Flight_Controller`](KiCAD/Drone_Flight_Controller) | V3 KiCad schematic, PCB layout, and Gerber files (`ESP32-S3-MINI-1`) |
| [`CAD/Drone_Flight_Controller.stl`](CAD/Drone_Flight_Controller.stl) | 3D PCB export |
| [`docs/HARDWARE_V3.md`](docs/HARDWARE_V3.md) | Verified V3 GPIO pinout, analog scaling, power tree, and PCB errata |
| [`docs/datasheets`](docs/datasheets) | `BNO055` IMU and `DPS368` barometer datasheets |
| [`docs/archive`](docs/archive) | Historical V1 investigation handoff notes |
| [`groundstation/boden.py`](groundstation/boden.py) | Python `pygame` + Xbox/keyboard Wi-Fi UDP ground station (`50 Hz`, CRC-16) |
| [`firmware`](firmware) | V2 flight controller firmware (to be initialized after stack selection) |

---

## V2 Incremental Bring-Up Roadmap

Instead of building unused state machines upfront, every stage produces a verifiable hardware milestone:

1. **Stage 0 — Board Bring-Up & Sensor Self-Test**
   - Verify LEDs (`GPIO8–14`), buzzer (`GPIO21`), 4S battery ADC (`GPIO5`), `DPS368` barometer over SPI (`GPIO34–37`), and resolve/verify `BNO055` UART communication (`GPIO43/44`, `GPIO7` reset).
2. **Stage 1 — Bidirectional Wi-Fi UDP Link & Failsafe**
   - Connect [`boden.py`](groundstation/boden.py) to the ESP32-S3 SoftAP (`WIFI_PS_NONE`), validate `200 ms` link-loss failsafe, and stream live telemetry back on UDP port `14551`.
3. **Stage 2 — Motor / ESC Bench Validation (Props Off)**
   - Verify ESC protocol (DShot or fast PWM via `74AHC1G125` buffers on `GPIO1–4`), individual motor spin/direction checks, and explicit arming interlocks.
4. **Stage 3 — Axis Sign Check, Rate/Angle PID & First Hover**
   - Handheld pitch/roll/yaw sign verification, cascaded angle->rate PID tuning, and first tethered/untethered stabilized hover.
