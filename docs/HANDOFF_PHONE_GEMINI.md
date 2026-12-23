---
title: "Drone V2 Offline Field Handoff (Phone Gemini)"
summary: "Self-contained hardware, flight controller, live UDP PID tuning, offline workflow, tuning playbook, and full verbatim code exports."
date: "2026-12-23"
tags: [drone, v2, handoff, offline, pid, tuning, esp32s3]
---

# Drone V2 — Offline Field Handoff für Phone-Gemini

> **Kontext:** Dieses Dokument ist **100 % eigenständig** (kein Repo-Zugriff nötig). Felix ist mit dem Team offline am Prüfstand / im `Drone-V3-FC` WLAN (`192.168.4.1`) und baut einen neuen Tuning-Aufbau. Alle relevanten Spezifikationen, Live-Tuning-Parameter, Fehlerbilder und **vollständige, ungekürzte Code-Exporte** stehen direkt unten.

---

## 1. Rolle & Kommunikationsstil (verbindlich)

- **Sprache:** Deutsch im Chat (englische Fachbegriffe/Identifier normal mischen).
- **Stil:** Direkt, kollegial auf Augenhöhe, technisch präzise, null Floskeln, null Lobhudelei.
- **Co-Build-Prinzip:** Felix will viel Verantwortung an AI abgeben, aber echte Entscheidungen verstehen und selbst treffen. Gib immer klare Empfehlungen + Trade-offs + konkrete Zahlen.
- **Sicherheit zuerst:** Bei 4S LiPo + `9450`-Props sofort widersprechen, wenn etwas mechanisch oder softwareseitig riskant ist. Falsche Annahmen klar widerlegen.
- **Wenn unsicher:** Mit `⚠ LOW CONFIDENCE:` markieren und die exakte Lücke benennen. Niemals raten.

---

## 2. Aktueller Systemstand & Hardware (V3 PCB)

| Bereich | Wert / Zustand |
|---|---|
| **MCU** | `ESP32-S3-MINI-1-N8` (8 MB Flash, kein PSRAM, native USB-Serial/JTAG `GPIO19/20`, Linux `/dev/ttyACM0`) |
| **IMU** | Bosch `BNO055` über `UART0` (`GPIO43` TX / `GPIO44` RX, `~RESET` auf `GPIO7`, `115200` Baud) |
| **IMU-Ausrichtung** | Hardware-Remap Preset `P7` (`AXIS_MAP_CONFIG=0x24`, `AXIS_MAP_SIGN=0x05`) + `makeInputFromFelixFrame(...)` |
| **Fusion** | BNO055 interner **`IMU`-Modus (`0x08`, 100 Hz, ohne Magnetometer)** — kein eigener Attitude-Kalman nötig |
| **Barometer** | Infineon `DPS368` auf `FSPI` (`CS=34, MOSI=35, SCK=36, MISO=37`) |
| **Akku-Messung** | `GPIO5` (`ADC1_CH4`), kalibriert: **`BATT_DIVIDER_RATIO = 6.695f`** (`4S` LiPo, `13.2 V` Arming-Minimum) |
| **Strom-Messung** | `GPIO6` (`ADC1_CH5`), `INA195` (`100 V/V`, `0.1 V/A` Annahme bei `1 mΩ` Shunt — unter Last prüfen) |
| **Antrieb** | `CNHL 5000mAh 4S 40C`, `2212 / 920KV`, `9450` self-locking Props, generische `40A 2-4S` PWM-ESCs (`5V/3A` BEC) |
| **ESC-PWM** | **`250 Hz` (`4 ms` Periode)**, `14-bit` LEDC Kanäle `2-5`, `1000..2000 µs` (vorher `50 Hz`, in diesem Update angehoben) |
| **Thermolimit** | Hard-Cap **`max_throttle = 0.72` (72%)** auf 4S mit `9450`-Props (in Firmware UND Bridge erzwungen) |
| **Wi-Fi / UDP** | SoftAP **`Drone-V3-FC`**, IP **`192.168.4.1`**, Uplink `14550` (`50 Hz`, `29 B` Control + `48 B` Live-`TUNE`), Downlink `14551` (`50 Hz`, `80 B` `TELM`) |
| **LEDs / Buzzer** | 7 LEDs (`GPIO8-14`: Heartbeat, Armed, Error, GPS, BattLow, Signal, Video), Buzzer `GPIO21` (LEDC ch `0`) |
| **GPS** | `u-blox NEO-8M` auf `GPIO17/18` (bei reinem PCB-Test `detected=NO`) |

### Verifizierte V3-PCB-Errata & Fallen
1. **MicroSD-Slot `J3` Pin 6 (`VSS`) liegt auf `+3V3` statt `GND`!** Slot leer lassen, sonst klemmt er den gemeinsamen `FSPI`-Bus (`DPS368`). Logging läuft komplett am Laptop (`logs/flight_*.csv`).
2. **BNO055 teilt `GPIO43/44` (`UART0`) mit ESP32-S3-ROM-Bootloader-Logs.** Nach einem Reset kann der BNO055 hängen → **1× kurz USB-C / Akku ab- und wieder anstecken (Cold Power-Cycle)** bringt ihn sofort sauber zurück.
3. **Arduino-ESP32 v2/v3/v4:** `motors.cpp` & `main.cpp` haben `#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)` Guards (`ledcAttachChannel` / `ledcWriteChannel`), baut auf Windows (v2.x) und Linux (v4.x) fehlerfrei.
4. **Serial-Hardening:** Gefährliche 1-Zeichen-Kommandos `A`/`C`/`1-4` wurden entfernt! Nur noch `!`-geframte Kommandos (`!ARM 1`, `!CAL`, `!PULSE <1-4>`, `!STOP`, `!PID`, `!PID RESET`). Not-Aus (`Space`, `x`, `X`, `0`, `!STOP`) geht immer.
5. **Linux udev + no-reset:** `/etc/udev/rules.d/70-esp32s3-drone.rules` setzt `uaccess` + `ID_MM_DEVICE_IGNORE=1` (`ModemManager` ignoriert das Board). `imu_viewer/server.py` toggelt auf POSIX kein `DTR/RTS` mehr und löscht `HUPCL`, sodass Verbinden das Board nicht mehr resettet.

### Verifizierter F450 Props-Out Mixer & Body-Frame (`flight_controller.h`)
Front = **weiße Arme / XT60**. Rechte-Hand-Regel:
- `pitch_deg > 0` = Nase **HOCH** (`-imu.roll_deg`, Rate `-imu.gyro_x_dps`)
- `roll_deg > 0` = Rechte Seite **RUNTER** (`-imu.pitch_deg`, Rate `-imu.gyro_y_dps`)
- `yaw_rate_dps > 0` = Nase **LINKS / CCW** von oben (`+imu.gyro_z_dps`)

| Motor | GPIO | Position | Prop | Mix-Formel |
|---|---:|---|---|---|
| **M1** | `GPIO1` | Vorne-Rechts (`FR`) | **CW** (schwarze Kappe) | `T + P - R + Y` |
| **M2** | `GPIO2` | Hinten-Rechts (`RR`) | **CCW** (silberne Kappe) | `T - P - R - Y` |
| **M3** | `GPIO3` | Vorne-Links (`FL`) | **CCW** (silberne Kappe) | `T + P + R - Y` |
| **M4** | `GPIO4` | Hinten-Links (`RL`) | **CW** (schwarze Kappe) | `T - P + R + Y` |

### Arming- & Failsafe-Interlocks (`main.cpp`)
- **Arming wird verweigert wenn:** Kalibrierung aktiv, kein RC-Link, IMU ungültig, `|roll| > 15°` oder `|pitch| > 15°`, `throttle >= 0.03`, oder 4S-Akku `< 13.20 V`.
- **Sofort-Disarm (`1000 µs` + PID-Reset) bei:** `ABORT (12)` (`Space`/`Esc`/Xbox `B`), RC-Link-Verlust (`500 ms` Firmware / `250 ms` UI-Stale Bridge-HOLD+DESCEND), IMU-Ausfall, oder `|roll| > 65°` / `|pitch| > 65°` (bei aktivem Gas).

---

## 3. Offline-Workflow & Bedienung (100 % ohne Internet)

1. **Laptop mit Drone-WLAN verbinden:** SSID `Drone-V3-FC` → IP der Drohne ist `192.168.4.1`.
2. **Groundstation starten:**
   ```bash
   cd ~/Documents/GitHub/drone/groundstation/web
   ./start.sh          # Echte Drohne 192.168.4.1:14550 + CSV-Log aktiv
   ./start.sh mock     # Mock-Drohne lokal (127.0.0.1:14550)
   ```
   UI liegt unter **`http://127.0.0.1:8765/`** (einzelne Offline-HTML-Datei, keine CDNs).
3. **3D Digital Twin (`imu_viewer`, Three.js r170 lokal unter `vendor/`):**
   ```bash
   uv run --python 3.12 --with pyserial ~/Documents/GitHub/drone/firmware/tools/imu_viewer/server.py --port /dev/ttyACM0 --http-port 8766
   ```
   Liegt unter **`http://127.0.0.1:8766/`** (läuft komplett offline!).
4. **Live-PID-Tuning im Web-UI (`TUNE`-Button oben rechts):**
   - Abschnitt **`FC PID PARAMETERS (LIVE UDP)`** mit allen 10 Parametern.
   - Presets: **`RIG (Ki=0)`** (sicherer Start fürs Rig-Tuning), **`DEFAULT`** (aktuelle Firmware-Defaults).
   - **`SEND → FC`** schickt ein 48-Byte-`TUNE`-Paket (`CRC-16-IBM`) 3× per UDP an `192.168.4.1:14550`; Bridge bestätigt mit `SEQ`.
   - Werte werden in `localStorage` (`gs_pid_v1`) gespeichert. *(Nach Stromausfall der Drohne wieder `SEND → FC` klicken — RAM-only, sicherer Fallback auf Firmware-Defaults!)*

### Steuerung (RC Mode 2)
| Funktion | Xbox | Keyboard |
|---|---|---|
| Roll / Pitch | Rechter Stick | Pfeiltasten |
| Yaw | Linker Stick ↔ | `A` / `D` |
| Throttle (`DIRECT`, loslassen = 0) | `RT` | `W` |
| Climb (`HOLD`, loslassen = halten) | Linker Stick ↕ | `W` / `S` |
| Precision (-60 %) | `LT` | `Shift` |
| **ARM / DISARM** (0.8 s halten, Gas=0, Sticks mittig) | `LB + RB` | `R` |
| **KILL** (sofort, latched) | `B` | `Space` / `Esc` |
| Takeoff / Land | `A` / `X` | `T` / `L` |
| Stabilize / Alt-Hold | `Y` | `1` / `2` |
| DIRECT / HOLD | D-Pad ◄ ► | `M` |
| Throttle-Cap ±5 % | D-Pad ▲ ▼ | `[` / `]` |
| Legende | — | `H` |

### Wichtige Serial-Kommandos (`115200` Baud, nur `!`-geframt für Motor-Aktionen)
- `a` — Komplettreport (IMU, Baro, Power, GPS, Motor, RC)
- `c` — Regler-Status (`body_RP`, `tgt_rate`, `u`, `mot`)
- `m` — Motor-Status | `u` — RC-UDP-Status
- `r` — IMU reinit | `z` — Baro tare | `b` — Buzzer | `l` — LED-Sweep | `i` / `n` — IMU/NDOF-Modus
- `!PID` — Aktuelle Live-PID-Werte ausgeben | `!PID RESET` — Zurück auf Defaults
- `!STOP` (oder `Space`/`x`/`0`) — Sofort DISARM (`1000 µs`)
- `!ARM 1` / `!ARM 0` — Bench-Arm (20 % Cap)
- `!PULSE 1`..`4` — Einzelmotor-Impuls (max 2 s mit Rampe)
- `!CAL` — ESC-Kalibrierung (`2000 µs`, nur ohne Akku!)

---

## 4. Tuning-Playbook & Diagnose-Tabelle

### Pflicht-Reihenfolge
1. **Props AB — Sign-Check:** Kurz armen, ~15–20 % Gas.
   - Drehrichtungen checken: `M1 FR=CW`, `M2 RR=CCW`, `M3 FL=CCW`, `M4 RL=CW`.
   - Nase runter kippen → `M1, M3` schneller, `M2, M4` langsamer.
   - Rechts runter kippen → `M1, M2` schneller, `M3, M4` langsamer.
   - Nase links (CCW) drehen → `M3, M2` (CCW-Props) schneller? **Achtung:** Im Props-Out-Mixer (`T+P-R+Y`, `T-P-R-Y`, `T+P+R-Y`, `T-P+R+Y`) bremsen `M1, M4` (CW) eine CCW-Drehung, also bei positivem `gyro_z_dps` (CCW) wird `u_yaw < 0` → `M2, M3` (CCW) schneller, `M1, M4` (CW) langsamer. Prüfen!
2. **Stufe 1 — `RIG (Ki=0)`:**
   - Start: `rp_kp=0.0008`, `rp_ki=0.0`, `rp_kd=0.00003`, `kp_angle=4.5`, `max_angle=20`, `max_throttle=0.60`, `rp_d_cutoff_hz=20`.
   - 4S-Akku MUSS mit drauf sein (Gewicht/CG/Trägheitsmoment!).
   - **`rp_kp` erhöhen** (Schritte `0.0002`), bis beim kurzen Stups schnelles Zittern/Oszillieren auftritt → **~25 % zurück**.
3. **Stufe 2 — `rp_kd` feintunen:**
   - In Schritten von `0.00001` erhöhen, bis Überschwinger sauber abgedämpft werden.
   - Sofort stoppen & zurück, falls Motoren hochfrequent singen, vibrieren oder warm werden!
4. **Stufe 3 — `kp_angle` (Äußerer Loop):**
   - `4.5` ist angenehm ruhig; `5.5–6.5` = knackiger, `3.0–4.0` = weicher.
5. **Stufe 4 — Tether / Freier Schwebeversuch:**
   - `rp_ki` wieder rein (`0.0004–0.0006`) gegen CG-/Akku-Offset.
   - `yaw_kp` (`0.0030`) & `yaw_ki` (`0.0010–0.0015`) erst im freien Tether/Hover nachziehen.
   - `max_throttle` zurück auf `0.72` (Thermolimit 4S + `9450`!).

### Schnell-Diagnose am Prüfstand
| Symptom | Wahrscheinliche Ursache | Was tun |
|---|---|---|
| Flippt in 0.2 s beim Abheben | Falsches Vorzeichen / vertauschte Motoren / falsche Prop-Richtung | Sofort `KILL`, Props ab, Sign-Check + Motor-Mapping wiederholen |
| Schnelles, feines Zittern (5–15 Hz) / heiße Motoren | `rp_kd` zu hoch oder Vibration auf Gyro | `rp_kd` halbieren, `rp_d_cutoff_hz` von `20` → `15` Hz |
| Langsameres Wackeln (1–4 Hz), schaukelt sich auf | `rp_kp` zu hoch | `rp_kp` um 20–30 % senken |
| Kippt träge weg, korrigiert zu schwach | `rp_kp` zu niedrig (oder zu wenig Gas) | `rp_kp` in `0.0002`-Schritten erhöhen |
| Überschwingt 2–3× nach Stups / Stick-Loslassen | `rp_kd` zu niedrig | `rp_kd` um `+0.00001` erhöhen |
| Hängt dauerhaft 3–5° schief (ohne Stick) | `rp_ki = 0` oder CG verschoben | Im Tether `rp_ki = 0.0004–0.0006` aktivieren; Akku mittig sichern |
| `overruns` steigt bei BNO055 / IMU fehlt nach Reset | Bekannter V3 `UART0`/Bootloader-Effekt | 1× kurz USB-C & LiPo ab/an (Cold Power-Cycle) |
| `ESC` zuckt oder piept dauerhaft | PWM-Kalibrierung oder 250 Hz Inkompatibilität | Props ab → `!CAL` nur ohne Akku testen; sonst `PWM_FREQ_HZ` checken |

---

## 5. Vollständige Code-Exporte (1:1 aus Branch `v2`)


### `firmware/platformio.ini`

````ini
[env:esp32s3_v3]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino

; Auto-detect upload/monitor port (COM9 on laptop, COM10 on desktop).
; Pass --upload-port COMx explicitly when multiple serial ports are present.
monitor_speed = 115200

build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
    -DCORE_DEBUG_LEVEL=0
    -Wall
    -Wextra
````


### `firmware/include/board_v3.h`

````cpp
#pragma once

#include <stdint.h>

// Verified V3 PCB GPIO pinout (TOP/GND Flight Controller V3, ESP32-S3-MINI-1-N8).
namespace board_v3 {

// ESC PWM outputs via 74AHC1G125 5 V buffers (active-low ~OE tied to GND).
constexpr uint8_t PIN_MOTOR_1 = 1;
constexpr uint8_t PIN_MOTOR_2 = 2;
constexpr uint8_t PIN_MOTOR_3 = 3;
constexpr uint8_t PIN_MOTOR_4 = 4;
constexpr uint8_t MOTOR_PINS[4] = {PIN_MOTOR_1, PIN_MOTOR_2, PIN_MOTOR_3, PIN_MOTOR_4};

// Analog sensing (ADC1 works concurrently with Wi-Fi).
constexpr uint8_t PIN_BATT_ADC = 5;   // ADC1_CH4, 43k / 10k divider -> V_BATT = 5.3 * V_ADC
constexpr uint8_t PIN_CURR_ADC = 6;   // ADC1_CH5, INA195 100 V/V output
constexpr float BATT_DIVIDER_RATIO = 6.695f;  // Calibrated on V3 board: 15.80 V DMM / 2.360 V ADC (raw=2839); schematic nominal 43k/10k = 5.3f.
constexpr float CURR_SENSE_V_PER_A = 0.1f;  // INA195 (100 V/V) assuming 1 mOhm external shunt; calibrate under known load.

// BNO055 IMU (UART mode, shared UART0 pins on V3 PCB).
constexpr uint8_t PIN_IMU_RESET = 7;   // Active-low ~RESET
constexpr uint8_t PIN_IMU_TX = 43;     // ESP U0TXD -> BNO055 COM1 (RXD)
constexpr uint8_t PIN_IMU_RX = 44;     // ESP U0RXD <- BNO055 COM0 (TXD)
constexpr uint32_t IMU_UART_BAUD = 115200;
// On-chip BNO055 axis remap for V3 B.Cu upside-down mount (preset P7: X=-X, Y=+Y, Z=-Z, true PCB frame).
constexpr uint8_t IMU_AXIS_MAP_CONFIG = 0x24;
constexpr uint8_t IMU_AXIS_MAP_SIGN = 0x05;

// Groundstation Wi-Fi AP & UDP uplink/downlink (matches groundstation/boden.py).
constexpr const char *WIFI_AP_SSID = "Drone-V3-FC";
constexpr uint16_t UDP_CTRL_PORT = 14550;
constexpr uint16_t UDP_TELEM_PORT = 14551;
constexpr uint32_t RC_LINK_TIMEOUT_MS = 500;

// 7 discrete active-high status LEDs.
constexpr uint8_t PIN_LED_HEARTBEAT = 8;   // D13
constexpr uint8_t PIN_LED_ARMED = 9;       // D12
constexpr uint8_t PIN_LED_ERROR = 10;      // D11
constexpr uint8_t PIN_LED_GPS = 11;        // D10
constexpr uint8_t PIN_LED_BATT_LOW = 12;   // D9
constexpr uint8_t PIN_LED_SIGNAL = 13;     // D8
constexpr uint8_t PIN_LED_VIDEO = 14;      // D19
constexpr uint8_t LED_PINS[7] = {
    PIN_LED_HEARTBEAT,
    PIN_LED_ARMED,
    PIN_LED_ERROR,
    PIN_LED_GPS,
    PIN_LED_BATT_LOW,
    PIN_LED_SIGNAL,
    PIN_LED_VIDEO,
};
constexpr const char *LED_NAMES[7] = {
    "Heartbeat(D13/GPIO8)",
    "Armed(D12/GPIO9)",
    "Error(D11/GPIO10)",
    "GPS(D10/GPIO11)",
    "BattLow(D9/GPIO12)",
    "Signal(D8/GPIO13)",
    "Video(D19/GPIO14)",
};

// GPS UART (u-blox NEO-8M).
constexpr uint8_t PIN_GPS_TX = 17;
constexpr uint8_t PIN_GPS_RX = 18;

// Piezo buzzer driven by low-side NPN 2N2222A (active-high).
constexpr uint8_t PIN_BUZZER = 21;

// FSPI bus: DPS368 barometer + MicroSD J3 (keep J3 empty due to V3 erratum #1).
constexpr uint8_t PIN_BARO_CS = 34;
constexpr uint8_t PIN_SPI_MOSI = 35;
constexpr uint8_t PIN_SPI_SCK = 36;
constexpr uint8_t PIN_SPI_MISO = 37;
constexpr uint8_t PIN_SD_CS = 39;

}  // namespace board_v3
````


### `firmware/include/flight_controller.h`

````cpp
#pragma once

// Portable, hardware-free cascaded flight controller for TOP/GND FC V3.
// Based on sim/flight_controller.hpp (100 Hz BNO055 IMU mode + direct gyro rates).
// Configured for Felix's verified F450 test frame (Front = white arms / XT60, Props-Out):
//   M1 (GPIO1): Front-Right (FR), CW   (hole / black cap -> +Z CCW reaction torque)
//   M2 (GPIO2): Rear-Right  (RR), CCW  (no hole / white cap -> -Z CW reaction torque)
//   M3 (GPIO3): Front-Left  (FL), CCW  (no hole / white cap -> -Z CW reaction torque)
//   M4 (GPIO4): Rear-Left   (RL), CW   (hole / black cap -> +Z CCW reaction torque)

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace v2_control {

constexpr float kPi = 3.14159265358979323846f;

inline float clampf(float value, float lo, float hi) {
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

// Gains and limits for a single-axis PID loop.
struct PidConfig {
    float kp = 0.0f;
    float ki = 0.0f;
    float kd = 0.0f;
    float d_cutoff_hz = 20.0f;  // 1st-order low-pass cutoff on the D-term
    float i_limit = 0.12f;      // Symmetric cap on |I-term| contribution
    float out_limit = 0.30f;    // Symmetric output limit [-out_limit, +out_limit]

    PidConfig() = default;
    PidConfig(float p, float i, float d, float cutoff_hz, float i_lim, float out_lim)
        : kp(p), ki(i), kd(d), d_cutoff_hz(cutoff_hz), i_limit(i_lim), out_limit(out_lim) {}
};

// Reusable PID controller with:
//   - derivative-on-measurement (avoids D-kick on sudden stick changes)
//   - dt-invariant 1st-order low-pass filter on the D-term
//   - conditional anti-windup (freezes I when saturated in the same direction)
//   - safe dt guards and clean reset on disarm
class PidController {
public:
    explicit PidController(const PidConfig &cfg = PidConfig{}) : cfg_(cfg) {}

    void setConfig(const PidConfig &cfg) { cfg_ = cfg; }
    const PidConfig &config() const { return cfg_; }

    void reset() {
        integral_ = 0.0f;
        prev_measurement_ = 0.0f;
        d_filtered_ = 0.0f;
        has_prev_ = false;
    }

    float step(float setpoint, float measurement, float dt_s, bool allow_i = true) {
        if (!std::isfinite(setpoint) || !std::isfinite(measurement) || !std::isfinite(dt_s)) {
            return 0.0f;
        }
        if (dt_s <= 1.0e-5f) {
            return 0.0f;
        }
        constexpr float kMaxDtS = 0.05f;  // 50 ms cap prevents huge I jumps after pauses
        if (dt_s > kMaxDtS) {
            dt_s = kMaxDtS;
        }

        const float error = setpoint - measurement;
        const float p_term = cfg_.kp * error;

        // Derivative-on-measurement: minus sign opposes rapid changes in the measured rate.
        float d_term = 0.0f;
        if (has_prev_) {
            const float raw_d = -(measurement - prev_measurement_) / dt_s;
            if (cfg_.d_cutoff_hz > 0.0f) {
                const float rc = 1.0f / (2.0f * kPi * cfg_.d_cutoff_hz);
                const float alpha = dt_s / (rc + dt_s);
                d_filtered_ += alpha * (raw_d - d_filtered_);
            } else {
                d_filtered_ = raw_d;
            }
            d_term = cfg_.kd * d_filtered_;
        } else {
            d_filtered_ = 0.0f;
            has_prev_ = true;
        }
        prev_measurement_ = measurement;

        // Candidate integral with conditional anti-windup.
        float candidate_i = integral_;
        if (allow_i && cfg_.ki > 0.0f) {
            const float current_total = p_term + (cfg_.ki * integral_) + d_term;
            const bool sat_high = (current_total >= cfg_.out_limit) && (error > 0.0f);
            const bool sat_low = (current_total <= -cfg_.out_limit) && (error < 0.0f);
            if (!sat_high && !sat_low) {
                const float max_integral_state = cfg_.i_limit / cfg_.ki;
                candidate_i = clampf(integral_ + error * dt_s, -max_integral_state, max_integral_state);
            }
        }
        integral_ = candidate_i;

        const float i_term = cfg_.ki * integral_;
        const float output = p_term + i_term + d_term;
        return clampf(output, -cfg_.out_limit, cfg_.out_limit);
    }

    float integralState() const { return integral_; }
    float filteredDerivative() const { return d_filtered_; }

private:
    PidConfig cfg_;
    float integral_ = 0.0f;
    float prev_measurement_ = 0.0f;
    float d_filtered_ = 0.0f;
    bool has_prev_ = false;
};

// Complete configuration for the cascaded Angle-P -> Rate-PID -> Props-Out X-Quad mixer.
struct ControlConfig {
    // Outer loop: stick angle limits and P-gains (output: target rate in deg/s per deg error).
    float max_angle_deg = 25.0f;
    float kp_angle_roll = 4.5f;
    float kp_angle_pitch = 4.5f;

    // Rate ceilings (deg/s) for inner loop setpoints.
    float max_rate_dps = 180.0f;
    float max_yaw_rate_dps = 120.0f;

    // Inner loop: rate PIDs (input: deg/s, output: normalized mixer command).
    PidConfig roll_rate{0.0010f, 0.0006f, 0.000045f, 20.0f, 0.12f, 0.30f};
    PidConfig pitch_rate{0.0010f, 0.0006f, 0.000045f, 20.0f, 0.12f, 0.30f};
    PidConfig yaw_rate{0.0030f, 0.0015f, 0.0f, 15.0f, 0.10f, 0.25f};

    // Throttle boundaries and safety caps (4S + 9450 props).
    float min_active_throttle = 0.04f;  // Below this: motors 0.0 and PIDs stay reset
    float idle_spin_throttle = 0.05f;   // 1050 us floor, above measured 1035 us spin-up
    float max_throttle = 0.72f;         // Matches MotorBank::FLIGHT_MAX_THROTTLE

    // Shift all 4 motors together on saturation to preserve stabilizing torque differences.
    bool enable_desaturation = true;
};

// Controller input in the RIGHT-HANDED BODY FRAME (white arms / XT60 facing FORWARD):
//   roll_deg / roll_rate_dps   : Right wing DOWN > 0
//   pitch_deg / pitch_rate_dps : Nose UP > 0
//   yaw_rate_dps               : Nose LEFT / CCW from above > 0
struct ControlInput {
    bool armed = false;
    float rc_roll = 0.0f;       // [-1, +1]: +1 commands right wing down
    float rc_pitch = 0.0f;      // [-1, +1]: +1 commands nose up
    float rc_yaw = 0.0f;        // [-1, +1]: +1 commands nose left (CCW from above)
    float rc_throttle = 0.0f;   // [0, 1]

    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float roll_rate_dps = 0.0f;
    float pitch_rate_dps = 0.0f;
    float yaw_rate_dps = 0.0f;
};

// Normalized motor throttles matching MotorBank::setThrottle(m1, m2, m3, m4).
struct ControlOutput {
    float motor[4] = {0.0f, 0.0f, 0.0f, 0.0f};  // [M1=FR, M2=RR, M3=FL, M4=RL]
    float target_roll_rate_dps = 0.0f;
    float target_pitch_rate_dps = 0.0f;
    float target_yaw_rate_dps = 0.0f;
    float u_roll = 0.0f;
    float u_pitch = 0.0f;
    float u_yaw = 0.0f;
    bool saturated = false;
};

// Maps BNO055 P7 PCB readings and groundstation/boden.py sticks into Felix's F450 body frame.
// Verified against Dec 8 forward-tilt CSV (nose down -> imu.roll_deg = +27.7 deg):
//   body pitch (nose up > 0)        = -imu.roll_deg,  rate = -imu.gyro_x_dps
//   body roll  (right wing down >0) = -imu.pitch_deg, rate = -imu.gyro_y_dps
//   body yaw   (CCW nose left > 0)  = +imu.yaw_deg,   rate = +imu.gyro_z_dps
// Pilot sticks (boden.py):
//   rc_roll  = +rc.roll  (right stick / D -> right wing down)
//   rc_pitch = -rc.pitch (forward stick / W -> nose down)
//   rc_yaw   = -rc.yaw   (right yaw stick -> nose right / CW)
inline ControlInput makeInputFromFelixFrame(bool armed,
                                            float rc_roll,
                                            float rc_pitch,
                                            float rc_yaw,
                                            float rc_throttle,
                                            float imu_roll_deg,
                                            float imu_pitch_deg,
                                            float imu_gx_dps,
                                            float imu_gy_dps,
                                            float imu_gz_dps) {
    ControlInput in{};
    in.armed = armed;
    in.rc_roll = rc_roll;
    in.rc_pitch = -rc_pitch;
    in.rc_yaw = -rc_yaw;
    in.rc_throttle = rc_throttle;
    in.pitch_deg = -imu_roll_deg;
    in.roll_deg = -imu_pitch_deg;
    in.pitch_rate_dps = -imu_gx_dps;
    in.roll_rate_dps = -imu_gy_dps;
    in.yaw_rate_dps = imu_gz_dps;
    return in;
}

class FlightController {
public:
    explicit FlightController(const ControlConfig &cfg = ControlConfig{})
        : cfg_(cfg),
          roll_pid_(cfg.roll_rate),
          pitch_pid_(cfg.pitch_rate),
          yaw_pid_(cfg.yaw_rate) {}

    void setConfig(const ControlConfig &cfg) {
        cfg_ = cfg;
        roll_pid_.setConfig(cfg.roll_rate);
        pitch_pid_.setConfig(cfg.pitch_rate);
        yaw_pid_.setConfig(cfg.yaw_rate);
    }

    const ControlConfig &config() const { return cfg_; }

    void reset() {
        roll_pid_.reset();
        pitch_pid_.reset();
        yaw_pid_.reset();
    }

    ControlOutput update(const ControlInput &in, float dt_s) {
        ControlOutput out{};

        const float rc_throttle = clampf(in.rc_throttle, 0.0f, 1.0f);
        if (!in.armed || rc_throttle < cfg_.min_active_throttle) {
            reset();
            return out;  // All motors 0.0f
        }

        // 1. Clamp pilot sticks and compute outer-loop angle targets.
        const float rc_roll = clampf(in.rc_roll, -1.0f, 1.0f);
        const float rc_pitch = clampf(in.rc_pitch, -1.0f, 1.0f);
        const float rc_yaw = clampf(in.rc_yaw, -1.0f, 1.0f);

        const float target_roll_deg = rc_roll * cfg_.max_angle_deg;
        const float target_pitch_deg = rc_pitch * cfg_.max_angle_deg;

        // 2. Outer Angle-P loop -> target angular rates (deg/s).
        //    Yaw skips angle hold and commands angular rate directly.
        out.target_roll_rate_dps = clampf(
            (target_roll_deg - in.roll_deg) * cfg_.kp_angle_roll,
            -cfg_.max_rate_dps,
            cfg_.max_rate_dps);
        out.target_pitch_rate_dps = clampf(
            (target_pitch_deg - in.pitch_deg) * cfg_.kp_angle_pitch,
            -cfg_.max_rate_dps,
            cfg_.max_rate_dps);
        out.target_yaw_rate_dps = rc_yaw * cfg_.max_yaw_rate_dps;

        // 3. Inner Rate-PID loop -> symmetric mixer commands.
        const bool allow_i = (rc_throttle >= cfg_.idle_spin_throttle);
        out.u_roll = roll_pid_.step(out.target_roll_rate_dps, in.roll_rate_dps, dt_s, allow_i);
        out.u_pitch = pitch_pid_.step(out.target_pitch_rate_dps, in.pitch_rate_dps, dt_s, allow_i);
        out.u_yaw = yaw_pid_.step(out.target_yaw_rate_dps, in.yaw_rate_dps, dt_s, allow_i);

        // 4. Verified Props-Out X-Quad Mixer (Felix's F450 frame, orthogonal columns):
        //      M1 (GPIO1, Front-Right, CW ): T + P - R + Y
        //      M2 (GPIO2, Rear-Right,  CCW): T - P - R - Y
        //      M3 (GPIO3, Front-Left,  CCW): T + P + R - Y
        //      M4 (GPIO4, Rear-Left,   CW ): T - P + R + Y
        const float throttle = clampf(rc_throttle, cfg_.idle_spin_throttle, cfg_.max_throttle);
        float raw[4] = {
            throttle + out.u_pitch - out.u_roll + out.u_yaw,  // M1: FR CW
            throttle - out.u_pitch - out.u_roll - out.u_yaw,  // M2: RR CCW
            throttle + out.u_pitch + out.u_roll - out.u_yaw,  // M3: FL CCW
            throttle - out.u_pitch + out.u_roll + out.u_yaw,  // M4: RL CW
        };

        // 5. Throttle-shift desaturation: shift all 4 motors together on saturation
        //    so stabilizing torque differences survive near min/max throttle.
        float min_m = raw[0];
        float max_m = raw[0];
        for (int i = 1; i < 4; ++i) {
            min_m = std::min(min_m, raw[i]);
            max_m = std::max(max_m, raw[i]);
        }

        const bool hit_high = (max_m > cfg_.max_throttle);
        const bool hit_low = (min_m < cfg_.idle_spin_throttle);
        out.saturated = hit_high || hit_low;

        if (cfg_.enable_desaturation && out.saturated) {
            if (hit_high) {
                const float shift = max_m - cfg_.max_throttle;
                for (float &m : raw) {
                    m -= shift;
                }
            } else if (hit_low) {
                const float shift = cfg_.idle_spin_throttle - min_m;
                for (float &m : raw) {
                    m += shift;
                }
            }
        }

        for (int i = 0; i < 4; ++i) {
            out.motor[i] = clampf(raw[i], cfg_.idle_spin_throttle, cfg_.max_throttle);
        }
        return out;
    }

private:
    ControlConfig cfg_;
    PidController roll_pid_;
    PidController pitch_pid_;
    PidController yaw_pid_;
};

}  // namespace v2_control
````


### `firmware/include/motors.h`

````cpp
#pragma once

#include <Arduino.h>
#include <stdint.h>

/**
 * Safety-interlocked 4-channel ESC PWM driver for V3 hardware.
 * Uses LEDC channels 2-5 (Timers 1 & 2) so buzzer PWM on channel 0 cannot interfere.
 */
class MotorBank {
public:
    static constexpr uint32_t PWM_FREQ_HZ = 250;  // 4 ms period: 5x lower lag than 50 Hz, safe for generic 40A PWM ESCs & 2000 us cal
    static constexpr uint8_t PWM_RES_BITS = 14;
    static constexpr uint16_t PWM_MIN_US = 1000;
    static constexpr uint16_t PWM_MAX_US = 2000;
    static constexpr float BENCH_MAX_THROTTLE = 0.20f;   // 1200 us hard bench ceiling.
    static constexpr float FLIGHT_MAX_THROTTLE = 0.72f;  // Thermal cap for 9450 props on 4S.
    static constexpr uint32_t BENCH_PULSE_MAX_MS = 2000;
    static constexpr uint32_t RAMP_MS = 250;
    static constexpr uint32_t CAL_TIMEOUT_MS = 45000;
    static constexpr uint16_t VIEWER_BENCH_MAX_US = 1250;
    static constexpr uint32_t VIEWER_WATCHDOG_MS = 1500;

    void begin();
    void arm();
    void disarm();
    // ESC throttle-range calibration (2000 us on M1-M4). Refuses if battery is connected.
    bool startCalibration(bool battery_connected);

    // Stage 2 bench API: spins one motor for at most 2.0 s (2.5 s hard limit) with soft ramp.
    bool startBenchPulse(uint8_t motor_idx, float throttle, uint32_t duration_ms = BENCH_PULSE_MAX_MS);

    // 3D Viewer direct PWM bench API: clamped [1000..1250 us], auto-disarms after 1.5 s without refresh.
    bool setBenchChannelUs(uint8_t motor_idx, uint16_t pulse_us);
    bool setBenchAllUs(uint16_t pulse_us);
    bool consumeWatchdogTriggered();

    // Stage 3 flight API: applies normalized [0.0 .. max_throttle] commands when armed.
    void setThrottle(float m1, float m2, float m3, float m4);

    void update();
    void printStatus(Stream &out) const;

    bool isArmed() const { return armed_; }
    bool isCalibrating() const { return calibrating_; }
    uint16_t pulseUs(uint8_t idx) const { return (idx < 4) ? current_us_[idx] : PWM_MIN_US; }

private:
    void writeChannelUs(uint8_t idx, uint16_t pulse_us);
    void writeAllIdle();
    static float clampf(float val, float lo, float hi);

    static constexpr uint8_t LEDC_CHANNELS[4] = {2, 3, 4, 5};

    bool armed_ = false;
    bool calibrating_ = false;
    uint32_t cal_start_ms_ = 0;
    float max_throttle_ = FLIGHT_MAX_THROTTLE;
    uint16_t current_us_[4] = {PWM_MIN_US, PWM_MIN_US, PWM_MIN_US, PWM_MIN_US};

    bool pulse_active_ = false;
    uint8_t pulse_motor_ = 0;
    float pulse_target_throttle_ = 0.0f;
    uint32_t pulse_start_ms_ = 0;
    uint32_t pulse_duration_ms_ = 0;

    bool viewer_cmd_active_ = false;
    uint32_t viewer_last_cmd_ms_ = 0;
    bool watchdog_tripped_ = false;
};
````


### `firmware/src/motors.cpp`

````cpp
#include "motors.h"

#include <math.h>

#include "board_v3.h"

constexpr uint8_t MotorBank::LEDC_CHANNELS[4];

float MotorBank::clampf(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

void MotorBank::begin() {
    armed_ = false;
    calibrating_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    watchdog_tripped_ = false;
    digitalWrite(board_v3::PIN_LED_ARMED, LOW);
    digitalWrite(board_v3::PIN_LED_ERROR, LOW);

    for (uint8_t i = 0; i < 4; ++i) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcAttachChannel(board_v3::MOTOR_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS, LEDC_CHANNELS[i]);
#else
        ledcSetup(LEDC_CHANNELS[i], PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(board_v3::MOTOR_PINS[i], LEDC_CHANNELS[i]);
#endif
    }
    writeAllIdle();
}

void MotorBank::arm() {
    if (calibrating_) {
        return;
    }
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    writeAllIdle();
    armed_ = true;
    digitalWrite(board_v3::PIN_LED_ARMED, HIGH);
}

void MotorBank::disarm() {
    armed_ = false;
    calibrating_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    writeAllIdle();
    digitalWrite(board_v3::PIN_LED_ARMED, LOW);
    digitalWrite(board_v3::PIN_LED_ERROR, LOW);
}

bool MotorBank::startCalibration(bool battery_connected) {
    if (battery_connected) {
        disarm();
        return false;
    }
    armed_ = false;
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    calibrating_ = true;
    cal_start_ms_ = millis();
    digitalWrite(board_v3::PIN_LED_ARMED, HIGH);
    digitalWrite(board_v3::PIN_LED_ERROR, HIGH);
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, PWM_MAX_US);
    }
    return true;
}

void MotorBank::writeChannelUs(uint8_t idx, uint16_t pulse_us) {
    if (idx >= 4) return;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > PWM_MAX_US) pulse_us = PWM_MAX_US;

    current_us_[idx] = pulse_us;
    const float period_us = 1000000.0f / static_cast<float>(PWM_FREQ_HZ);
    const uint32_t full_scale = 1UL << PWM_RES_BITS;
    const uint32_t duty = static_cast<uint32_t>(lroundf((pulse_us * full_scale) / period_us));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWriteChannel(LEDC_CHANNELS[idx], duty);
#else
    ledcWrite(LEDC_CHANNELS[idx], duty);
#endif
}

void MotorBank::writeAllIdle() {
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, PWM_MIN_US);
    }
}

bool MotorBank::startBenchPulse(uint8_t motor_idx, float throttle, uint32_t duration_ms) {
    if (!armed_ || calibrating_ || motor_idx >= 4) {
        return false;
    }
    if (duration_ms == 0) {
        return false;
    }
    if (duration_ms > 2500) {
        duration_ms = 2500;
    }

    writeAllIdle();
    viewer_cmd_active_ = false;
    pulse_motor_ = motor_idx;
    pulse_target_throttle_ = clampf(throttle, 0.0f, BENCH_MAX_THROTTLE);
    pulse_duration_ms_ = duration_ms;
    pulse_start_ms_ = millis();
    pulse_active_ = true;
    return true;
}

bool MotorBank::setBenchChannelUs(uint8_t motor_idx, uint16_t pulse_us) {
    if (!armed_ || calibrating_ || motor_idx >= 4) {
        return false;
    }
    pulse_active_ = false;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > VIEWER_BENCH_MAX_US) pulse_us = VIEWER_BENCH_MAX_US;
    writeChannelUs(motor_idx, pulse_us);
    viewer_last_cmd_ms_ = millis();
    viewer_cmd_active_ = (current_us_[0] > PWM_MIN_US || current_us_[1] > PWM_MIN_US ||
                          current_us_[2] > PWM_MIN_US || current_us_[3] > PWM_MIN_US);
    return true;
}

bool MotorBank::setBenchAllUs(uint16_t pulse_us) {
    if (!armed_ || calibrating_) {
        return false;
    }
    pulse_active_ = false;
    if (pulse_us < PWM_MIN_US) pulse_us = PWM_MIN_US;
    if (pulse_us > VIEWER_BENCH_MAX_US) pulse_us = VIEWER_BENCH_MAX_US;
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, pulse_us);
    }
    viewer_last_cmd_ms_ = millis();
    viewer_cmd_active_ = (pulse_us > PWM_MIN_US);
    return true;
}

bool MotorBank::consumeWatchdogTriggered() {
    const bool triggered = watchdog_tripped_;
    watchdog_tripped_ = false;
    return triggered;
}

void MotorBank::setThrottle(float m1, float m2, float m3, float m4) {
    if (!armed_ || calibrating_) {
        if (calibrating_) {
            disarm();
        } else {
            writeAllIdle();
        }
        return;
    }
    pulse_active_ = false;
    viewer_cmd_active_ = false;
    const float cmds[4] = {m1, m2, m3, m4};
    for (uint8_t i = 0; i < 4; ++i) {
        const float t = clampf(cmds[i], 0.0f, max_throttle_);
        const uint16_t us = static_cast<uint16_t>(lroundf(PWM_MIN_US + t * (PWM_MAX_US - PWM_MIN_US)));
        writeChannelUs(i, us);
    }
}

void MotorBank::update() {
    if (calibrating_) {
        if (millis() - cal_start_ms_ >= CAL_TIMEOUT_MS) {
            disarm();
        }
        return;
    }
    if (armed_ && viewer_cmd_active_ && (millis() - viewer_last_cmd_ms_ >= VIEWER_WATCHDOG_MS)) {
        watchdog_tripped_ = true;
        disarm();
        return;
    }
    if (!armed_) {
        if (pulse_active_) {
            disarm();
        }
        return;
    }
    if (!pulse_active_) {
        return;
    }

    const uint32_t elapsed = millis() - pulse_start_ms_;
    if (elapsed >= pulse_duration_ms_) {
        pulse_active_ = false;
        writeAllIdle();
        return;
    }

    float scale = 1.0f;
    const uint32_t ramp = (RAMP_MS * 2 <= pulse_duration_ms_) ? RAMP_MS : (pulse_duration_ms_ / 2);
    if (elapsed < ramp && ramp > 0) {
        scale = static_cast<float>(elapsed) / static_cast<float>(ramp);
    } else if (elapsed > pulse_duration_ms_ - ramp && ramp > 0) {
        scale = static_cast<float>(pulse_duration_ms_ - elapsed) / static_cast<float>(ramp);
    }

    const float eff_throttle = clampf(pulse_target_throttle_ * scale, 0.0f, BENCH_MAX_THROTTLE);
    const uint16_t target_us = static_cast<uint16_t>(lroundf(PWM_MIN_US + eff_throttle * (PWM_MAX_US - PWM_MIN_US)));
    for (uint8_t i = 0; i < 4; ++i) {
        writeChannelUs(i, (i == pulse_motor_) ? target_us : PWM_MIN_US);
    }
}

void MotorBank::printStatus(Stream &out) const {
    char active_buf[8] = "NONE";
    if (pulse_active_) {
        snprintf(active_buf, sizeof(active_buf), "M%u", static_cast<unsigned>(pulse_motor_ + 1));
    }
    out.printf("[MOTOR] armed=%s cal=%s freq=%luHz us=[%u,%u,%u,%u] active=%s\n",
               armed_ ? "YES" : "NO",
               calibrating_ ? "YES" : "NO",
               static_cast<unsigned long>(PWM_FREQ_HZ),
               current_us_[0], current_us_[1], current_us_[2], current_us_[3],
               active_buf);
}
````


### `firmware/include/udp_link.h`

````cpp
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
````


### `firmware/src/udp_link.cpp`

````cpp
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
        if (pkt_len == static_cast<int>(TUNE_PACKET_SIZE) && n == static_cast<int>(TUNE_PACKET_SIZE)) {
            TunePacketWire tw{};
            memcpy(&tw, raw, TUNE_PACKET_SIZE);
            if (tw.magic != TUNE_MAGIC) {
                ++cmd_.rx_bad_magic;
                continue;
            }
            uint8_t crc_buf[TUNE_PACKET_SIZE] = {};
            memcpy(crc_buf, raw, TUNE_PACKET_SIZE);
            crc_buf[TUNE_PACKET_SIZE - 2] = 0;
            crc_buf[TUNE_PACKET_SIZE - 1] = 0;
            if (tw.crc16 != crc16Ibm(crc_buf, TUNE_PACKET_SIZE)) {
                ++cmd_.rx_bad_crc;
                continue;
            }
            const bool finite_ok =
                isfinite(tw.kp_angle) && isfinite(tw.rp_kp) && isfinite(tw.rp_ki) &&
                isfinite(tw.rp_kd) && isfinite(tw.rp_d_cutoff_hz) && isfinite(tw.yaw_kp) &&
                isfinite(tw.yaw_ki) && isfinite(tw.max_angle_deg) && isfinite(tw.max_throttle) &&
                isfinite(tw.idle_spin);
            if (!finite_ok) {
                ++cmd_.rx_bad_crc;
                continue;
            }
            peer_ip_ = udp_.remoteIP();
            has_peer_ = true;
            if (tw.seq == last_tune_seq_) {
                continue;  // Dedupe repeated UDP sends
            }
            last_tune_seq_ = tw.seq;
            tune_.seq = tw.seq;
            tune_.kp_angle = clampf(tw.kp_angle, 0.5f, 12.0f);
            tune_.rp_kp = clampf(tw.rp_kp, 0.0f, 0.01f);
            tune_.rp_ki = clampf(tw.rp_ki, 0.0f, 0.01f);
            tune_.rp_kd = clampf(tw.rp_kd, 0.0f, 0.001f);
            tune_.rp_d_cutoff_hz = clampf(tw.rp_d_cutoff_hz, 5.0f, 45.0f);
            tune_.yaw_kp = clampf(tw.yaw_kp, 0.0f, 0.02f);
            tune_.yaw_ki = clampf(tw.yaw_ki, 0.0f, 0.02f);
            tune_.max_angle_deg = clampf(tw.max_angle_deg, 5.0f, 45.0f);
            tune_.max_throttle = clampf(tw.max_throttle, 0.15f, 0.72f);  // 4S thermal hard cap
            tune_.idle_spin = clampf(tw.idle_spin, 0.04f, 0.15f);
            tune_pending_ = true;
            continue;
        }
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

bool UdpLink::consumeTune(PidTuneCommand &out) {
    if (!tune_pending_) {
        return false;
    }
    out = tune_;
    tune_pending_ = false;
    return true;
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
````


### `firmware/include/sensors.h`

````cpp
#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <stdint.h>

#include "bno055_uart.h"
#include "dps368.h"
#include "gps_nmea.h"

/**
 * Clean orientation & angular-rate snapshot ready for flight-control loops.
 * Roll, pitch, and yaw are derived from the unit quaternion (degrees).
 */
struct ImuData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    float qw = 1.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float yaw_deg = 0.0f;
    float gyro_x_dps = 0.0f;
    float gyro_y_dps = 0.0f;
    float gyro_z_dps = 0.0f;
    float mag_x_ut = 0.0f;
    float mag_y_ut = 0.0f;
    float mag_z_ut = 0.0f;
    float mag_norm_ut = 0.0f;
    uint8_t calib_sys = 0;
    uint8_t calib_gyro = 0;
    uint8_t calib_accel = 0;
    uint8_t calib_mag = 0;
    uint8_t calib_raw = 0;
    uint32_t overrun_count = 0;
    bool using_mag = false;
};

/**
 * Barometric pressure, temperature, and tare-referenced relative altitude.
 */
struct BaroData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    float pressure_hpa = 0.0f;
    float temp_c = 0.0f;
    float raw_altitude_m = 0.0f;
    float altitude_m = 0.0f; // EMA-filtered height relative to tare (m).
};

/**
 * 4S battery voltage and INA195 current-sense voltage from ADC1.
 */
struct PowerData {
    bool valid = false;
    uint32_t timestamp_ms = 0;
    uint16_t batt_raw_adc = 0;
    float batt_adc_v = 0.0f;
    float batt_v = 0.0f;
    float curr_sensor_v = 0.0f;
    float curr_a = 0.0f;
    bool on_battery = false; // True when batt_v > 2.0 V (vs. USB-only).
};

/**
 * Unified snapshot of all onboard V3 sensors.
 */
struct SensorSnapshot {
    ImuData imu;
    BaroData baro;
    PowerData power;
    GpsData gps;
};

/**
 * Hardware-abstracted sensor manager for the ESP32-S3 flight controller.
 * Keeps UART/SPI/ADC timing and bus recovery isolated from control algorithms.
 */
class SensorHub {
public:
    bool begin();
    void update();

    const ImuData &imu() const { return state_.imu; }
    const BaroData &baro() const { return state_.baro; }
    const PowerData &power() const { return state_.power; }
    const GpsData &gps() const { return state_.gps; }
    SensorSnapshot snapshot() const { return state_; }

    bool setImuUseMag(bool enable_mag);
    bool reinitImu();
    void tareAltitude();
    void refreshPower() { updatePower(); }
    void printReport(Stream &out) const;

private:
    bool initBaro();
    bool initImu(bool enable_mag);
    void initAdc();
    void updateImu();
    void updateBaro();
    void updatePower();
    static void quatToEulerDeg(float qw, float qx, float qy, float qz,
                               float &roll_deg, float &pitch_deg, float &yaw_deg);

    SPIClass fspi_{FSPI};
    Dps368Spi baro_drv_;
    Bno055Uart imu_drv_;
    GpsNmea gps_drv_;

    SensorSnapshot state_{};
    bool baro_ready_ = false;
    bool imu_ready_ = false;
    float ref_pressure_hpa_ = 1013.25f;

    uint32_t next_imu_us_ = 0;
    uint32_t next_baro_ms_ = 0;
    uint32_t next_power_ms_ = 0;
    uint32_t imu_sample_idx_ = 0;
};
````


### `firmware/src/sensors.cpp`

````cpp
#include "sensors.h"

#include <math.h>

#include "board_v3.h"

namespace {

constexpr uint32_t IMU_PERIOD_US = 10000UL;   // 100 Hz
constexpr uint32_t BARO_PERIOD_MS = 100UL;    // 10 Hz
constexpr uint32_t POWER_PERIOD_MS = 500UL;   // 2 Hz
constexpr float BARO_EMA_ALPHA = 0.25f;
constexpr float RAD_TO_DEG_F = 57.2957795f;

int16_t readI16(const uint8_t *p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

}  // namespace

bool SensorHub::begin() {
    initAdc();
    updatePower();

    const bool baro_ok = initBaro();
    const bool imu_ok = initImu(false);  // Default: IMU mode (without magnetometer).
    gps_drv_.begin(Serial2, board_v3::PIN_GPS_TX, board_v3::PIN_GPS_RX, 9600);
    state_.gps = gps_drv_.data();

    const uint32_t now_ms = millis();
    next_imu_us_ = micros();
    next_baro_ms_ = now_ms + BARO_PERIOD_MS;
    next_power_ms_ = now_ms + POWER_PERIOD_MS;
    return baro_ok && imu_ok;
}

void SensorHub::update() {
    gps_drv_.poll();
    state_.gps = gps_drv_.data();

    if (imu_ready_) {
        const uint32_t now_us = micros();
        if (static_cast<int32_t>(now_us - next_imu_us_) >= 0) {
            next_imu_us_ += IMU_PERIOD_US;
            if (static_cast<int32_t>(now_us - next_imu_us_) > 20000L) {
                next_imu_us_ = now_us + IMU_PERIOD_US;
            }
            updateImu();
        }
    }

    const uint32_t now_ms = millis();
    if (baro_ready_ && static_cast<int32_t>(now_ms - next_baro_ms_) >= 0) {
        next_baro_ms_ = now_ms + BARO_PERIOD_MS;
        updateBaro();
    }
    if (static_cast<int32_t>(now_ms - next_power_ms_) >= 0) {
        next_power_ms_ = now_ms + POWER_PERIOD_MS;
        updatePower();
    }
}

bool SensorHub::initBaro() {
    baro_ready_ = baro_drv_.begin(
        fspi_, board_v3::PIN_SPI_SCK, board_v3::PIN_SPI_MISO, board_v3::PIN_SPI_MOSI, board_v3::PIN_BARO_CS);
    if (!baro_ready_) {
        state_.baro.valid = false;
        return false;
    }

    float t = 0.0f;
    float p = 0.0f;
    baro_drv_.readSample(t, p);
    ref_pressure_hpa_ = (p > 300.0f && p < 1200.0f) ? p : 1013.25f;

    state_.baro.valid = true;
    state_.baro.timestamp_ms = millis();
    state_.baro.temp_c = t;
    state_.baro.pressure_hpa = p;
    state_.baro.raw_altitude_m = 0.0f;
    state_.baro.altitude_m = 0.0f;
    return true;
}

bool SensorHub::initImu(bool enable_mag) {
    imu_ready_ = false;
    state_.imu.valid = false;
    imu_drv_.begin(Serial1, board_v3::PIN_IMU_RX, board_v3::PIN_IMU_TX, board_v3::PIN_IMU_RESET,
                   board_v3::IMU_UART_BAUD);

    // Ensure at least 750 ms from MCU boot before first BNO055 probe.
    if (millis() < 750) {
        delay(750 - millis());
    }

    uint8_t id = 0;
    uint8_t raw_st = 0;
    Bno055Uart::Status st = Bno055Uart::Status::ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        raw_st = 0;
        st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
        if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
            break;
        }
        delay(100);
    }

    // Only pulse GPIO7 ~RESET if the IMU did not already respond cleanly.
    if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
        Serial.printf("[IMU_DIAG] pre_reset st=%u raw=0x%02X id=0x%02X\n",
                      static_cast<unsigned>(st), raw_st, id);

        // 1) Long GPIO7 hard reset with GPIO43/44 cleanly detached from UART0.
        Serial1.end();
        pinMode(board_v3::PIN_IMU_TX, OUTPUT);
        digitalWrite(board_v3::PIN_IMU_TX, HIGH);
        imu_drv_.hardReset(100, 900, false);
        imu_drv_.begin(Serial1, board_v3::PIN_IMU_RX, board_v3::PIN_IMU_TX, board_v3::PIN_IMU_RESET,
                       board_v3::IMU_UART_BAUD);
        for (int attempt = 1; attempt <= 3; ++attempt) {
            raw_st = 0;
            st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
            if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
                break;
            }
            delay(150);
        }

        // 2) Fallback: TX-low hard reset.
        if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
            Serial.printf("[IMU_DIAG] post_hard_reset st=%u raw=0x%02X id=0x%02X\n",
                          static_cast<unsigned>(st), raw_st, id);
            imu_drv_.hardReset(100, 900, true);
            raw_st = 0;
            st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
        }

        // 3) Fallback: UART-only soft reset (150 ms TX idle clears BNO055 parser timeout).
        if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
            delay(150);
            while (Serial1.available() > 0) {
                (void)Serial1.read();
            }
            uint8_t wr_raw = 0;
            (void)imu_drv_.writeReg(Bno055Uart::REG_SYS_TRIGGER, Bno055Uart::SYS_TRIGGER_RST_SYS, &wr_raw);
            delay(850);
            for (int attempt = 1; attempt <= 3; ++attempt) {
                raw_st = 0;
                st = imu_drv_.readRegs(Bno055Uart::REG_CHIP_ID, &id, 1, &raw_st);
                if (st == Bno055Uart::Status::OK && id == Bno055Uart::EXPECTED_CHIP_ID) {
                    break;
                }
                delay(100);
            }
            Serial.printf("[IMU_DIAG] post_soft_reset st=%u raw=0x%02X id=0x%02X\n",
                          static_cast<unsigned>(st), raw_st, id);
        }
    }

    if (st != Bno055Uart::Status::OK || id != Bno055Uart::EXPECTED_CHIP_ID) {
        return false;
    }

    Bno055Uart::Status cfg_st = imu_drv_.setAxisRemap(board_v3::IMU_AXIS_MAP_CONFIG, board_v3::IMU_AXIS_MAP_SIGN);
    if (cfg_st != Bno055Uart::Status::OK) {
        Serial.printf("[IMU_DIAG] remap_or_mode_fail step=remap st=%u\n", static_cast<unsigned>(cfg_st));
        return false;
    }

    const uint8_t target_mode = enable_mag ? Bno055Uart::OPR_MODE_NDOF : Bno055Uart::OPR_MODE_IMU;
    cfg_st = imu_drv_.configureMode(target_mode);
    if (cfg_st != Bno055Uart::Status::OK) {
        Serial.printf("[IMU_DIAG] remap_or_mode_fail step=mode st=%u\n", static_cast<unsigned>(cfg_st));
        return false;
    }

    state_.imu.using_mag = enable_mag;
    state_.imu.overrun_count = 0;
    imu_sample_idx_ = 0;
    imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &state_.imu.calib_raw, 1);
    state_.imu.calib_sys = (state_.imu.calib_raw >> 6) & 0x03;
    state_.imu.calib_gyro = (state_.imu.calib_raw >> 4) & 0x03;
    state_.imu.calib_accel = (state_.imu.calib_raw >> 2) & 0x03;
    state_.imu.calib_mag = state_.imu.calib_raw & 0x03;

    imu_ready_ = true;
    updateImu();
    next_imu_us_ = micros() + IMU_PERIOD_US;
    return true;
}

void SensorHub::initAdc() {
    analogReadResolution(12);
    analogSetPinAttenuation(board_v3::PIN_BATT_ADC, ADC_11db);
    analogSetPinAttenuation(board_v3::PIN_CURR_ADC, ADC_11db);
}

bool SensorHub::setImuUseMag(bool enable_mag) {
    if (!imu_ready_) {
        return initImu(enable_mag);
    }
    if (imu_drv_.setAxisRemap(board_v3::IMU_AXIS_MAP_CONFIG, board_v3::IMU_AXIS_MAP_SIGN) !=
        Bno055Uart::Status::OK) {
        return false;
    }

    const uint8_t target_mode = enable_mag ? Bno055Uart::OPR_MODE_NDOF : Bno055Uart::OPR_MODE_IMU;
    if (imu_drv_.configureMode(target_mode) != Bno055Uart::Status::OK) {
        return false;
    }
    state_.imu.using_mag = enable_mag;
    imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &state_.imu.calib_raw, 1);
    next_imu_us_ = micros() + IMU_PERIOD_US;
    return true;
}

bool SensorHub::reinitImu() {
    return initImu(state_.imu.using_mag);
}

void SensorHub::tareAltitude() {
    if (baro_ready_ && state_.baro.pressure_hpa > 300.0f) {
        ref_pressure_hpa_ = state_.baro.pressure_hpa;
        state_.baro.raw_altitude_m = 0.0f;
        state_.baro.altitude_m = 0.0f;
    }
}

void SensorHub::updateImu() {
    // 26-byte burst (0x0E..0x27): Mag(6B) + Gyro(6B) + Euler(6B) + Quaternion(8B).
    uint8_t buf[26] = {};
    Bno055Uart::Status st = imu_drv_.readRegs(Bno055Uart::REG_MAG_DATA_X_LSB, buf, sizeof(buf));
    if (st == Bno055Uart::Status::ERR_BUS_OVERRUN) {
        ++state_.imu.overrun_count;
        delay(1);
        st = imu_drv_.readRegs(Bno055Uart::REG_MAG_DATA_X_LSB, buf, sizeof(buf));
    }
    if (st != Bno055Uart::Status::OK) {
        return;
    }

    ++imu_sample_idx_;
    if ((imu_sample_idx_ % 50) == 0) {
        uint8_t c = 0;
        if (imu_drv_.readRegs(Bno055Uart::REG_CALIB_STAT, &c, 1) == Bno055Uart::Status::OK) {
            state_.imu.calib_raw = c;
            state_.imu.calib_sys = (c >> 6) & 0x03;
            state_.imu.calib_gyro = (c >> 4) & 0x03;
            state_.imu.calib_accel = (c >> 2) & 0x03;
            state_.imu.calib_mag = c & 0x03;
        }
    }

    const float mx = readI16(buf + 0) / 16.0f;
    const float my = readI16(buf + 2) / 16.0f;
    const float mz = readI16(buf + 4) / 16.0f;
    state_.imu.mag_x_ut = mx;
    state_.imu.mag_y_ut = my;
    state_.imu.mag_z_ut = mz;
    state_.imu.mag_norm_ut = sqrtf(mx * mx + my * my + mz * mz);

    state_.imu.gyro_x_dps = readI16(buf + 6) / 16.0f;
    state_.imu.gyro_y_dps = readI16(buf + 8) / 16.0f;
    state_.imu.gyro_z_dps = readI16(buf + 10) / 16.0f;

    state_.imu.qw = readI16(buf + 18) / 16384.0f;
    state_.imu.qx = readI16(buf + 20) / 16384.0f;
    state_.imu.qy = readI16(buf + 22) / 16384.0f;
    state_.imu.qz = readI16(buf + 24) / 16384.0f;

    quatToEulerDeg(state_.imu.qw, state_.imu.qx, state_.imu.qy, state_.imu.qz,
                   state_.imu.roll_deg, state_.imu.pitch_deg, state_.imu.yaw_deg);
    state_.imu.timestamp_ms = millis();
    state_.imu.valid = true;
}

void SensorHub::updateBaro() {
    float t = 0.0f;
    float p = 0.0f;
    baro_drv_.readSample(t, p);

    state_.baro.temp_c = t;
    state_.baro.pressure_hpa = p;
    state_.baro.raw_altitude_m = 44330.0f * (1.0f - powf(p / ref_pressure_hpa_, 0.190295f));
    state_.baro.altitude_m += BARO_EMA_ALPHA * (state_.baro.raw_altitude_m - state_.baro.altitude_m);
    state_.baro.timestamp_ms = millis();
    state_.baro.valid = true;
}

void SensorHub::updatePower() {
    uint32_t batt_raw_sum = 0;
    uint32_t batt_mv_sum = 0;
    uint32_t curr_mv_sum = 0;
    constexpr int kSamples = 16;
    for (int i = 0; i < kSamples; ++i) {
        batt_raw_sum += analogRead(board_v3::PIN_BATT_ADC);
        batt_mv_sum += analogReadMilliVolts(board_v3::PIN_BATT_ADC);
        curr_mv_sum += analogReadMilliVolts(board_v3::PIN_CURR_ADC);
    }

    const float v_adc = static_cast<float>(batt_mv_sum) / (kSamples * 1000.0f);
    state_.power.batt_raw_adc = static_cast<uint16_t>(batt_raw_sum / kSamples);
    state_.power.batt_adc_v = v_adc;
    state_.power.batt_v = v_adc * board_v3::BATT_DIVIDER_RATIO;
    state_.power.curr_sensor_v = static_cast<float>(curr_mv_sum) / (kSamples * 1000.0f);
    state_.power.curr_a = state_.power.curr_sensor_v / board_v3::CURR_SENSE_V_PER_A;
    state_.power.on_battery = (state_.power.batt_v > 2.0f);
    state_.power.timestamp_ms = millis();
    state_.power.valid = true;
}

void SensorHub::quatToEulerDeg(float qw, float qx, float qy, float qz,
                               float &roll_deg, float &pitch_deg, float &yaw_deg) {
    const float sinr_cosp = 2.0f * (qw * qx + qy * qz);
    const float cosr_cosp = 1.0f - 2.0f * (qx * qx + qy * qy);
    roll_deg = atan2f(sinr_cosp, cosr_cosp) * RAD_TO_DEG_F;

    const float sinp = 2.0f * (qw * qy - qz * qx);
    if (fabsf(sinp) >= 1.0f) {
        pitch_deg = copysignf(90.0f, sinp);
    } else {
        pitch_deg = asinf(sinp) * RAD_TO_DEG_F;
    }

    const float siny_cosp = 2.0f * (qw * qz + qx * qy);
    const float cosy_cosp = 1.0f - 2.0f * (qy * qy + qz * qz);
    yaw_deg = atan2f(siny_cosp, cosy_cosp) * RAD_TO_DEG_F;
}

void SensorHub::printReport(Stream &out) const {
    out.println("=== SENSORS_REPORT ===");
    out.printf("[IMU]   valid=%s mode=%s R/P/Y=(%.1f, %.1f, %.1f) deg gyro=(%.2f, %.2f, %.2f) dps mag=(%.1f, %.1f, %.1f) uT |B|=%.1f calib=%u/%u/%u/%u overruns=%lu\n",
               state_.imu.valid ? "YES" : "NO",
               state_.imu.using_mag ? "NDOF" : "IMU",
               state_.imu.roll_deg, state_.imu.pitch_deg, state_.imu.yaw_deg,
               state_.imu.gyro_x_dps, state_.imu.gyro_y_dps, state_.imu.gyro_z_dps,
               state_.imu.mag_x_ut, state_.imu.mag_y_ut, state_.imu.mag_z_ut, state_.imu.mag_norm_ut,
               state_.imu.calib_sys, state_.imu.calib_gyro, state_.imu.calib_accel, state_.imu.calib_mag,
               static_cast<unsigned long>(state_.imu.overrun_count));
    out.printf("[BARO]  valid=%s P=%.2f hPa T=%.2f C rel_alt=%.2f m (raw=%.2f m, ref=%.2f hPa)\n",
               state_.baro.valid ? "YES" : "NO",
               state_.baro.pressure_hpa, state_.baro.temp_c,
               state_.baro.altitude_m, state_.baro.raw_altitude_m, ref_pressure_hpa_);
    out.printf("[POWER] valid=%s batt=%.2f V (v_adc=%.3f V, raw_adc=%u) curr_sense=%.3f V source=%s\n",
               state_.power.valid ? "YES" : "NO",
               state_.power.batt_v, state_.power.batt_adc_v,
               static_cast<unsigned>(state_.power.batt_raw_adc),
               state_.power.curr_sensor_v,
               state_.power.on_battery ? "BATTERY" : "USB_ONLY");
    out.printf("[GPS]   detected=%s fix=%s sats=%u qual=%u bytes_rx=%lu nmea_ok=%lu baud=%lu swapped=%s lat=%.6f lon=%.6f alt=%.1f m last=\"%s\"\n",
               state_.gps.detected ? "YES" : "NO",
               state_.gps.has_fix ? "YES" : "NO",
               state_.gps.satellites, state_.gps.fix_quality,
               static_cast<unsigned long>(state_.gps.bytes_rx),
               static_cast<unsigned long>(state_.gps.sentences_ok),
               static_cast<unsigned long>(state_.gps.baud),
               state_.gps.pins_swapped ? "YES" : "NO",
               state_.gps.lat_deg, state_.gps.lon_deg, state_.gps.altitude_m,
               state_.gps.last_sentence);
    out.println("=== SENSORS_REPORT_END ===");
}
````


### `firmware/src/main.cpp`

````cpp
#include <Arduino.h>
#include <WiFi.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "board_v3.h"
#include "flight_controller.h"
#include "motors.h"
#include "sensors.h"
#include "udp_link.h"

namespace {

enum class FlightState : uint8_t {
    DISARMED = 0,
    ARMED = 1,
    CALIBRATING = 2,
    FAILSAFE = 3,
};

constexpr uint8_t EVENT_ARM_CMD = 4;
constexpr uint8_t EVENT_ABORT_CMD = 12;
constexpr uint8_t EVENT_LAND_CMD = 14;
constexpr uint32_t CTRL_PERIOD_US = 10000UL;  // 100 Hz

SensorHub sensors;
MotorBank motors;
UdpLink rc_link(board_v3::RC_LINK_TIMEOUT_MS);
v2_control::FlightController flight_ctrl;

FlightState flight_state = FlightState::DISARMED;
bool flight_control_active = false;
uint32_t last_ctrl_us = 0;
uint32_t next_ctrl_us = 0;
uint8_t prev_rc_event = 0;
v2_control::ControlInput last_ctrl_in{};
v2_control::ControlOutput last_ctrl_out{};

bool stream_enabled = true;
uint32_t next_stream_us = 0;
uint32_t stream_tick = 0;
float bench_throttle = 0.10f;  // 10% (1100 us) default bench pulse.

uint8_t led_mask = 0x01;
bool heartbeat_auto = true;
bool wifi_enabled = false;

bool in_bang_cmd = false;
char bang_buf[48] = {};
size_t bang_len = 0;
uint32_t bang_start_ms = 0;

void setLedBit(uint8_t idx, bool on) {
    if (idx >= 7) {
        return;
    }
    digitalWrite(board_v3::LED_PINS[idx], on ? HIGH : LOW);
    if (on) {
        led_mask |= static_cast<uint8_t>(1U << idx);
    } else {
        led_mask &= static_cast<uint8_t>(~(1U << idx));
    }
}

void syncMotorLeds() {
    setLedBit(1, motors.isArmed() || motors.isCalibrating());
    setLedBit(2, motors.isCalibrating());
}

void setWifiAp(bool enable) {
    if (enable) {
        WiFi.mode(WIFI_AP);
        WiFi.setSleep(false);
        if (WiFi.softAP(board_v3::WIFI_AP_SSID)) {
            WiFi.setSleep(false);
            wifi_enabled = true;
            rc_link.begin(board_v3::UDP_CTRL_PORT);
            setLedBit(5, true);
            Serial.printf("[CMD] wifi=ON ip=%s\n", WiFi.softAPIP().toString().c_str());
        } else {
            rc_link.stop();
            wifi_enabled = false;
            setLedBit(5, false);
            WiFi.mode(WIFI_OFF);
            Serial.println("[CMD] wifi=OFF");
        }
    } else {
        rc_link.stop();
        WiFi.softAPdisconnect(true);
        WiFi.mode(WIFI_OFF);
        wifi_enabled = false;
        setLedBit(5, false);
        Serial.println("[CMD] wifi=OFF");
    }
}

void lockSafeOutputs() {
    // Keep ESC PWM pins strictly LOW before LEDC attaches 1000 us idle signal.
    for (uint8_t pin : board_v3::MOTOR_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    pinMode(board_v3::PIN_SD_CS, OUTPUT);
    digitalWrite(board_v3::PIN_SD_CS, HIGH);

    pinMode(board_v3::PIN_BARO_CS, OUTPUT);
    digitalWrite(board_v3::PIN_BARO_CS, HIGH);

    pinMode(board_v3::PIN_IMU_RESET, OUTPUT);
    digitalWrite(board_v3::PIN_IMU_RESET, HIGH);

    pinMode(board_v3::PIN_BUZZER, OUTPUT);
    digitalWrite(board_v3::PIN_BUZZER, LOW);

    for (uint8_t pin : board_v3::LED_PINS) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    led_mask = 0;
}

void runLedSweep(uint32_t step_ms = 35) {
    const uint8_t saved_mask = led_mask;
    for (uint8_t pin : board_v3::LED_PINS) {
        digitalWrite(pin, HIGH);
        delay(step_ms);
        digitalWrite(pin, LOW);
    }
    for (uint8_t i = 0; i < 7; ++i) {
        setLedBit(i, (saved_mask & (1U << i)) != 0);
    }
    if (heartbeat_auto) {
        setLedBit(0, true);
    }
    setLedBit(5, wifi_enabled);
    syncMotorLeds();
}

void runBuzzerChirp() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(board_v3::PIN_BUZZER, 2700, 8, 0);
    ledcWriteChannel(0, 128);
    delay(80);
    ledcWriteChannel(0, 0);
    ledcDetach(board_v3::PIN_BUZZER);
#else
    ledcSetup(0, 2700, 8);
    ledcAttachPin(board_v3::PIN_BUZZER, 0);
    ledcWrite(0, 128);
    delay(80);
    ledcWrite(0, 0);
    ledcDetachPin(board_v3::PIN_BUZZER);
#endif
    pinMode(board_v3::PIN_BUZZER, OUTPUT);
    digitalWrite(board_v3::PIN_BUZZER, LOW);
}

void runGpio0RcProbe() {
    const uint32_t strap_reg = *reinterpret_cast<volatile uint32_t *>(0x60004038UL);
    const uint32_t in_reg = *reinterpret_cast<volatile uint32_t *>(0x6000403CUL);
    Serial.printf("[GPIO0_PROBE] GPIO_STRAP_REG=0x%08lX GPIO_IN_REG=0x%08lX\n",
                  static_cast<unsigned long>(strap_reg), static_cast<unsigned long>(in_reg));

    pinMode(0, OUTPUT);
    digitalWrite(0, LOW);
    delay(30);
    int64_t t0 = esp_timer_get_time();
    pinMode(0, INPUT);
    bool rose_no_pullup = false;
    while ((esp_timer_get_time() - t0) < 50000LL) {
        if (digitalRead(0) == HIGH) {
            rose_no_pullup = true;
            break;
        }
    }
    Serial.printf("[GPIO0_PROBE] no_internal_pullup: rose=%s\n", rose_no_pullup ? "YES" : "NO");

    int64_t dt_min = INT64_MAX, dt_max = 0, dt_sum = 0;
    int ok_trials = 0;
    for (int i = 1; i <= 10; ++i) {
        pinMode(0, OUTPUT);
        digitalWrite(0, LOW);
        delay(30);
        t0 = esp_timer_get_time();
        pinMode(0, INPUT_PULLUP);
        int64_t dt_us = -1;
        while ((esp_timer_get_time() - t0) < 50000LL) {
            if (digitalRead(0) == HIGH) {
                dt_us = esp_timer_get_time() - t0;
                break;
            }
        }
        delay(30);
        if (dt_us >= 0) {
            ++ok_trials;
            if (dt_us < dt_min) dt_min = dt_us;
            if (dt_us > dt_max) dt_max = dt_us;
            dt_sum += dt_us;
        }
    }
    pinMode(0, INPUT_PULLUP);
    if (ok_trials > 0) {
        Serial.printf("[GPIO0_PROBE] summary(%d/10): min=%.2f ms avg=%.2f ms max=%.2f ms\n",
                      ok_trials, dt_min / 1000.0, (static_cast<double>(dt_sum) / ok_trials) / 1000.0,
                      dt_max / 1000.0);
    }
    Serial.println("=== GPIO0_PROBE_COMPLETE ===");
    next_ctrl_us = micros();
    next_stream_us = next_ctrl_us;
}

void emitUdpTelemetry() {
    if (!wifi_enabled || !rc_link.hasPeer()) {
        return;
    }

    const ImuData &imu = sensors.imu();
    const BaroData &baro = sensors.baro();
    const PowerData &power = sensors.power();
    const GpsData &gps = sensors.gps();
    const RcCommand &rc = rc_link.command();

    UdpLink::TelemetryPacketWire pkt{};
    pkt.timestamp_ms = millis();
    pkt.qw = imu.qw;
    pkt.qx = imu.qx;
    pkt.qy = imu.qy;
    pkt.qz = imu.qz;
    pkt.gx_dps = imu.gyro_x_dps;
    pkt.gy_dps = imu.gyro_y_dps;
    pkt.gz_dps = imu.gyro_z_dps;
    pkt.roll_deg = imu.roll_deg;
    pkt.pitch_deg = imu.pitch_deg;
    pkt.yaw_deg = imu.yaw_deg;
    pkt.baro_alt_m = baro.valid ? baro.altitude_m : 0.0f;
    pkt.baro_temp_c = baro.valid ? baro.temp_c : 0.0f;
    pkt.batt_v = power.batt_v;
    pkt.curr_a = power.curr_a;
    for (uint8_t i = 0; i < 4; ++i) {
        pkt.motor_us[i] = motors.pulseUs(i);
    }

    if (motors.isCalibrating()) {
        pkt.state = static_cast<uint8_t>(FlightState::CALIBRATING);
    } else if (motors.isArmed()) {
        pkt.state = static_cast<uint8_t>(FlightState::ARMED);
    } else {
        pkt.state = static_cast<uint8_t>(flight_state);
    }

    // Body-frame angles matching Felix's F450 frame (Front = white arms / XT60).
    pkt.roll_deg = -imu.pitch_deg;
    pkt.pitch_deg = -imu.roll_deg;
    pkt.yaw_deg = imu.yaw_deg;

    uint8_t flags = 0;
    if (imu.valid) flags |= static_cast<uint8_t>(1U << 0);
    if (baro.valid) flags |= static_cast<uint8_t>(1U << 1);
    if (rc.link_alive) flags |= static_cast<uint8_t>(1U << 2);
    if (power.on_battery) flags |= static_cast<uint8_t>(1U << 3);
    if (gps.has_fix) flags |= static_cast<uint8_t>(1U << 4);
    if (wifi_enabled) flags |= static_cast<uint8_t>(1U << 5);
    if (imu.using_mag) flags |= static_cast<uint8_t>(1U << 6);
    pkt.flags = flags;
    pkt.rc_rx_pps = rc.rx_pps;

    rc_link.sendTelemetry(board_v3::UDP_TELEM_PORT, pkt);
}

void emitViewerStream() {
    const ImuData &imu = sensors.imu();
    const unsigned long now_ms = static_cast<unsigned long>(millis());

    // 50 Hz IMU stream consumed by firmware/tools/imu_viewer/server.py.
    if (imu.valid) {
        Serial.printf("IMU,%lu,%.5f,%.5f,%.5f,%.5f,%.2f,%.2f,%.2f,%s,%02X,%lu\n",
                      static_cast<unsigned long>(imu.timestamp_ms),
                      imu.qw, imu.qx, imu.qy, imu.qz,
                      imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
                      imu.using_mag ? "NDOF" : "IMU",
                      imu.calib_raw,
                      static_cast<unsigned long>(imu.overrun_count));
    }

    // 10 Hz native ENV, MOT, and MAG streams.
    if ((stream_tick % 5) == 0) {
        const BaroData &baro = sensors.baro();
        const PowerData &power = sensors.power();
        Serial.printf("ENV,%lu,%.2f,%.2f,%.2f,%.2f,%u,%u,%u\n",
                      now_ms,
                      baro.valid ? (baro.pressure_hpa * 100.0f) : 0.0f,
                      baro.valid ? baro.temp_c : 0.0f,
                      power.batt_v,
                      power.curr_a,
                      static_cast<unsigned>(led_mask),
                      wifi_enabled ? 1U : 0U,
                      motors.isArmed() ? 1U : 0U);
        Serial.printf("MOT,%lu,%u,%u,%u,%u\n",
                      now_ms,
                      motors.pulseUs(0),
                      motors.pulseUs(1),
                      motors.pulseUs(2),
                      motors.pulseUs(3));
        if (imu.valid) {
            Serial.printf("MAG,%lu,%.2f,%.2f,%.2f\n",
                          static_cast<unsigned long>(imu.timestamp_ms),
                          imu.mag_x_ut,
                          imu.mag_y_ut,
                          imu.mag_z_ut);
        }
    }

    // 2 Hz native GPS stream.
    if ((stream_tick % 25) == 0) {
        const GpsData &gps = sensors.gps();
        Serial.printf("GPS,%lu,%u,%u,%u,%.6f,%.6f,%.1f\n",
                      now_ms,
                      gps.detected ? 1U : 0U,
                      gps.has_fix ? 3U : 0U,
                      static_cast<unsigned>(gps.satellites),
                      gps.lat_deg,
                      gps.lon_deg,
                      gps.altitude_m);
    }

    ++stream_tick;
}

void handleBenchMotorPulse(uint8_t motor_idx) {
    if (motors.isCalibrating()) {
        Serial.printf("[MOTOR] REFUSED M%u: calibration active (press SPACE)\n",
                      static_cast<unsigned>(motor_idx + 1));
        return;
    }
    if (!motors.isArmed()) {
        Serial.printf("[MOTOR] REFUSED M%u: system is DISARMED (send 'A' to arm)\n",
                      static_cast<unsigned>(motor_idx + 1));
        return;
    }
    const bool ok = motors.startBenchPulse(motor_idx, bench_throttle, MotorBank::BENCH_PULSE_MAX_MS);
    const unsigned pct = static_cast<unsigned>(lroundf(bench_throttle * 100.0f));
    const unsigned us = static_cast<unsigned>(lroundf(1000.0f + bench_throttle * 1000.0f));
    Serial.printf("[MOTOR] %s M%u pulse %u%% (%u us, %lums)\n",
                  ok ? "START" : "REFUSED",
                  static_cast<unsigned>(motor_idx + 1),
                  pct, us,
                  static_cast<unsigned long>(MotorBank::BENCH_PULSE_MAX_MS));
}

void adjustBenchThrottle(float delta) {
    bench_throttle += delta;
    if (bench_throttle < 0.06f) bench_throttle = 0.06f;
    if (bench_throttle > MotorBank::BENCH_MAX_THROTTLE) {
        bench_throttle = MotorBank::BENCH_MAX_THROTTLE;
    }
    const unsigned pct = static_cast<unsigned>(lroundf(bench_throttle * 100.0f));
    const unsigned us = static_cast<unsigned>(lroundf(1000.0f + bench_throttle * 1000.0f));
    Serial.printf("[MOTOR] bench_throttle=%u%% (%u us)\n", pct, us);
}

void disarmAll(FlightState next_state, const char *reason) {
    motors.disarm();
    flight_control_active = false;
    flight_ctrl.reset();
    last_ctrl_out = {};
    flight_state = next_state;
    syncMotorLeds();
    if (next_state == FlightState::FAILSAFE) {
        setLedBit(2, true);  // Keep Error LED lit until failsafe clears.
    }
    if (reason) {
        Serial.printf("[FLIGHT] %s\n", reason);
    }
}

void printPidConfig(Stream &out) {
    const v2_control::ControlConfig &c = flight_ctrl.config();
    out.printf("[PID] ang=%.2f maxA=%.0f rp=(%.5f,%.5f,%.6f@%.0fHz) yaw=(%.5f,%.5f) cap=%.2f idle=%.2f\n",
               c.kp_angle_roll,
               c.max_angle_deg,
               c.roll_rate.kp, c.roll_rate.ki, c.roll_rate.kd, c.roll_rate.d_cutoff_hz,
               c.yaw_rate.kp, c.yaw_rate.ki,
               c.max_throttle,
               c.idle_spin_throttle);
}

void applyPidTune(const PidTuneCommand &t) {
    v2_control::ControlConfig cfg = flight_ctrl.config();
    cfg.kp_angle_roll = t.kp_angle;
    cfg.kp_angle_pitch = t.kp_angle;
    cfg.roll_rate.kp = t.rp_kp;
    cfg.roll_rate.ki = t.rp_ki;
    cfg.roll_rate.kd = t.rp_kd;
    cfg.roll_rate.d_cutoff_hz = t.rp_d_cutoff_hz;
    cfg.pitch_rate.kp = t.rp_kp;
    cfg.pitch_rate.ki = t.rp_ki;
    cfg.pitch_rate.kd = t.rp_kd;
    cfg.pitch_rate.d_cutoff_hz = t.rp_d_cutoff_hz;
    cfg.yaw_rate.kp = t.yaw_kp;
    cfg.yaw_rate.ki = t.yaw_ki;
    cfg.max_angle_deg = t.max_angle_deg;
    cfg.max_throttle = t.max_throttle;
    cfg.idle_spin_throttle = t.idle_spin;
    flight_ctrl.setConfig(cfg);
    if (!motors.isArmed()) {
        flight_ctrl.reset();
    }
    Serial.printf("[PID] LIVE_UPDATE seq=%u ", static_cast<unsigned>(t.seq));
    printPidConfig(Serial);
}

void printControlStatus(Stream &out) {
    const ImuData &imu = sensors.imu();
    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    const char *st_name = "DISARMED";
    switch (flight_state) {
        case FlightState::ARMED:
            st_name = "ARMED";
            break;
        case FlightState::CALIBRATING:
            st_name = "CALIBRATING";
            break;
        case FlightState::FAILSAFE:
            st_name = "FAILSAFE";
            break;
        default:
            break;
    }
    out.printf("[CTRL]  state=%s active=%s body_RP=(%.1f, %.1f) deg tgt_rate=(%.1f, %.1f, %.1f) dps u=(%.3f, %.3f, %.3f) mot=[%u,%u,%u,%u]\n",
               st_name,
               flight_control_active ? "YES" : "NO",
               body_roll, body_pitch,
               last_ctrl_out.target_roll_rate_dps,
               last_ctrl_out.target_pitch_rate_dps,
               last_ctrl_out.target_yaw_rate_dps,
               last_ctrl_out.u_roll,
               last_ctrl_out.u_pitch,
               last_ctrl_out.u_yaw,
               motors.pulseUs(0), motors.pulseUs(1), motors.pulseUs(2), motors.pulseUs(3));
}

void tryArmFlight() {
    if (motors.isCalibrating()) {
        Serial.println("[FLIGHT] ARM REFUSED: calibration active");
        return;
    }
    if (!rc_link.isLinkAlive()) {
        Serial.println("[FLIGHT] ARM REFUSED: no RC link");
        return;
    }
    const ImuData &imu = sensors.imu();
    if (!imu.valid) {
        Serial.println("[FLIGHT] ARM REFUSED: IMU not valid");
        return;
    }
    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    if (fabsf(body_roll) > 15.0f || fabsf(body_pitch) > 15.0f) {
        Serial.printf("[FLIGHT] ARM REFUSED: not level (R=%.1f P=%.1f deg)\n", body_roll, body_pitch);
        return;
    }
    if (rc_link.command().throttle >= 0.03f) {
        Serial.printf("[FLIGHT] ARM REFUSED: throttle not zero (%.2f)\n", rc_link.command().throttle);
        return;
    }
    const PowerData &power = sensors.power();
    if (power.on_battery && power.batt_v < 13.2f) {
        Serial.printf("[FLIGHT] ARM REFUSED: 4S battery empty (%.2f V < 13.20 V)\n", power.batt_v);
        return;
    }

    motors.arm();
    flight_ctrl.reset();
    last_ctrl_out = {};
    flight_control_active = true;
    flight_state = FlightState::ARMED;
    last_ctrl_us = micros();
    syncMotorLeds();
    runBuzzerChirp();
    Serial.println("[FLIGHT] ARMED (Stage 3 PID active, cap=72%)");
}

void stepFlightControl() {
    const RcCommand &rc = rc_link.command();
    const uint8_t evt = rc.event;
    const bool rising_edge = (evt != prev_rc_event);
    prev_rc_event = evt;

    // ABORT (12) always disarms immediately regardless of edge or control mode.
    if (evt == EVENT_ABORT_CMD && (motors.isArmed() || flight_control_active || flight_state == FlightState::ARMED)) {
        disarmAll(FlightState::DISARMED, "ABORT -> DISARMED");
        return;
    }

    if (rising_edge) {
        if (evt == EVENT_ARM_CMD && !motors.isArmed() && !flight_control_active) {
            tryArmFlight();
        } else if (evt == EVENT_LAND_CMD && flight_control_active && rc.throttle < 0.08f) {
            disarmAll(FlightState::DISARMED, "LAND -> DISARMED");
            return;
        }
    }

    // Clear FAILSAFE once RC link is back and throttle is zero.
    if (flight_state == FlightState::FAILSAFE && !motors.isArmed() &&
        rc.link_alive && rc.throttle < 0.03f) {
        flight_state = FlightState::DISARMED;
        syncMotorLeds();
        Serial.println("[FLIGHT] FAILSAFE cleared -> DISARMED");
    }

    if (!flight_control_active) {
        return;
    }
    if (!motors.isArmed()) {
        flight_control_active = false;
        flight_ctrl.reset();
        last_ctrl_out = {};
        if (flight_state == FlightState::ARMED) {
            flight_state = FlightState::DISARMED;
        }
        return;
    }
    if (!rc.link_alive) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: RC link lost -> DISARMED");
        return;
    }

    const ImuData &imu = sensors.imu();
    if (!imu.valid) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: IMU lost -> DISARMED");
        return;
    }

    const float body_roll = -imu.pitch_deg;
    const float body_pitch = -imu.roll_deg;
    if (rc.throttle >= flight_ctrl.config().min_active_throttle &&
        (fabsf(body_roll) > 65.0f || fabsf(body_pitch) > 65.0f)) {
        disarmAll(FlightState::FAILSAFE, "FAILSAFE: tilt > 65 deg -> DISARMED");
        return;
    }

    const uint32_t now_us = micros();
    float dt_s = static_cast<float>(now_us - last_ctrl_us) * 1.0e-6f;
    last_ctrl_us = now_us;
    if (dt_s <= 0.0f || dt_s > 0.05f) {
        dt_s = 0.01f;
    }

    last_ctrl_in = v2_control::makeInputFromFelixFrame(
        true,
        rc.roll, rc.pitch, rc.yaw, rc.throttle,
        imu.roll_deg, imu.pitch_deg,
        imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps);
    last_ctrl_out = flight_ctrl.update(last_ctrl_in, dt_s);
    motors.setThrottle(last_ctrl_out.motor[0], last_ctrl_out.motor[1],
                       last_ctrl_out.motor[2], last_ctrl_out.motor[3]);
}

void handleSerialCommand(int ch) {
    switch (ch) {
        case ' ':
        case 'x':
        case 'X':
        case '0':
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.println("[MOTOR] KILL -> DISARMED (1000 us)");
            break;
        // Motor arm, calibration, and pulse commands require '!'-framed syntax
        // (!ARM 1, !CAL, !PULSE <1-4>) to prevent accidental triggers from echo or ModemManager.
        case 'c':
            printControlStatus(Serial);
            break;
        case '+':
        case '=':
            adjustBenchThrottle(0.02f);
            break;
        case '-':
        case '_':
            adjustBenchThrottle(-0.02f);
            break;
        case 'm':
        case 'M':
            motors.printStatus(Serial);
            break;
        case 'a':
            sensors.refreshPower();
            sensors.printReport(Serial);
            motors.printStatus(Serial);
            rc_link.printStatus(Serial);
            break;
        case 'u':
        case 'U':
            rc_link.printStatus(Serial);
            break;
        case 'i':
        case 'I':
            Serial.printf("[CMD] mode=IMU %s\n", sensors.setImuUseMag(false) ? "OK" : "FAILED");
            break;
        case 'n':
        case 'N':
            Serial.printf("[CMD] mode=NDOF %s\n", sensors.setImuUseMag(true) ? "OK" : "FAILED");
            break;
        case 'z':
        case 'Z':
            sensors.tareAltitude();
            Serial.println("[CMD] baro_tare=0.00 m");
            break;
        case 'b':
        case 'B':
            runBuzzerChirp();
            Serial.println("[CMD] buzzer=OK");
            break;
        case 'l':
        case 'L':
            runLedSweep(60);
            Serial.println("[CMD] led_sweep=OK");
            break;
        case 's':
        case 'S':
            stream_enabled = !stream_enabled;
            next_stream_us = micros();
            Serial.printf("[CMD] stream=%s\n", stream_enabled ? "ON" : "PAUSED");
            break;
        case 'r':
        case 'R':
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.printf("[CMD] imu_reinit=%s\n", sensors.reinitImu() ? "OK" : "FAILED");
            sensors.printReport(Serial);
            break;
        case 'g':
        case 'G':
            disarmAll(FlightState::DISARMED, nullptr);
            runGpio0RcProbe();
            break;
        default:
            break;
    }
}

void handleBangCommand(const char *line) {
    if (strcmp(line, "STOP") == 0) {
        disarmAll(FlightState::DISARMED, nullptr);
        Serial.println("[CMD] STOP");
        return;
    }
    if (strcmp(line, "PID") == 0) {
        printPidConfig(Serial);
        return;
    }
    if (strcmp(line, "PID RESET") == 0) {
        flight_ctrl.setConfig(v2_control::ControlConfig{});
        if (!motors.isArmed()) {
            flight_ctrl.reset();
        }
        Serial.print("[PID] RESET ");
        printPidConfig(Serial);
        return;
    }
    if (strncmp(line, "ARM ", 4) == 0) {
        const int val = atoi(line + 4);
        if (val != 0) {
            if (motors.isCalibrating()) {
                Serial.println("[CMD] armed=REFUSED");
                return;
            }
            flight_control_active = false;
            flight_ctrl.reset();
            last_ctrl_out = {};
            motors.arm();
            flight_state = FlightState::ARMED;
            syncMotorLeds();
            Serial.println("[CMD] armed=1");
        } else {
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.println("[CMD] armed=0");
        }
        return;
    }
    if (strcmp(line, "CAL") == 0) {
        sensors.refreshPower();
        const float batt_v = sensors.power().batt_v;
        if (batt_v >= 2.0f) {
            disarmAll(FlightState::DISARMED, nullptr);
            Serial.printf("[MOTOR] CAL REFUSED: disconnect battery first! (batt=%.2f V)\n", batt_v);
            return;
        }
        flight_control_active = false;
        flight_ctrl.reset();
        last_ctrl_out = {};
        motors.startCalibration(false);
        flight_state = FlightState::CALIBRATING;
        syncMotorLeds();
        Serial.println("[MOTOR] CAL_HIGH (2000 us on M1-M4) -> Plug battery NOW, wait for 2 beeps, then press SPACE or send !STOP!");
        return;
    }
    if (strncmp(line, "PULSE ", 6) == 0) {
        char *endp = nullptr;
        const long ch = strtol(line + 6, &endp, 10);
        if (endp == line + 6 || ch < 1 || ch > 4) {
            Serial.println("[MOTOR] REFUSED PULSE: channel must be 1..4");
            return;
        }
        handleBenchMotorPulse(static_cast<uint8_t>(ch - 1));
        return;
    }
    if (strncmp(line, "MOT ", 4) == 0) {
        const char *args = line + 4;
        if (strncmp(args, "ALL ", 4) == 0) {
            char *endp = nullptr;
            const long raw_us = strtol(args + 4, &endp, 10);
            if (endp == args + 4) {
                Serial.println("[CMD] mot REFUSED");
                return;
            }
            long clamped = raw_us;
            if (clamped < MotorBank::PWM_MIN_US) clamped = MotorBank::PWM_MIN_US;
            if (clamped > MotorBank::VIEWER_BENCH_MAX_US) clamped = MotorBank::VIEWER_BENCH_MAX_US;
            const uint16_t us = static_cast<uint16_t>(clamped);
            if (motors.setBenchAllUs(us)) {
                Serial.printf("[CMD] mot ALL=%u\n", static_cast<unsigned>(us));
            } else {
                Serial.println("[CMD] mot REFUSED");
            }
            return;
        }
        char *endp = nullptr;
        const long ch = strtol(args, &endp, 10);
        if (endp == args || ch < 1 || ch > 4) {
            Serial.println("[CMD] mot REFUSED");
            return;
        }
        char *endp2 = nullptr;
        const long raw_us = strtol(endp, &endp2, 10);
        if (endp2 == endp) {
            Serial.println("[CMD] mot REFUSED");
            return;
        }
        long clamped = raw_us;
        if (clamped < MotorBank::PWM_MIN_US) clamped = MotorBank::PWM_MIN_US;
        if (clamped > MotorBank::VIEWER_BENCH_MAX_US) clamped = MotorBank::VIEWER_BENCH_MAX_US;
        const uint16_t us = static_cast<uint16_t>(clamped);
        if (motors.setBenchChannelUs(static_cast<uint8_t>(ch - 1), us)) {
            Serial.printf("[CMD] mot %u=%u\n", static_cast<unsigned>(ch), static_cast<unsigned>(us));
        } else {
            Serial.println("[CMD] mot REFUSED");
        }
        return;
    }
    if (strncmp(line, "LED ", 4) == 0) {
        const char *args = line + 4;
        if (strncmp(args, "ALL ", 4) == 0) {
            const bool val = (atoi(args + 4) != 0);
            heartbeat_auto = false;
            for (uint8_t i = 0; i < 7; ++i) {
                setLedBit(i, val);
            }
            Serial.printf("[CMD] led ALL=%d\n", val ? 1 : 0);
            return;
        }
        char *endp = nullptr;
        const long idx = strtol(args, &endp, 10);
        if (endp == args || idx < 0 || idx > 6) {
            return;
        }
        const bool val = (atoi(endp) != 0);
        if (idx == 0) {
            heartbeat_auto = false;
        }
        setLedBit(static_cast<uint8_t>(idx), val);
        Serial.printf("[CMD] led %ld=%d\n", idx, val ? 1 : 0);
        return;
    }
    if (strncmp(line, "WIFI ", 5) == 0) {
        setWifiAp(atoi(line + 5) != 0);
        return;
    }
}

}  // namespace

void setup() {
    lockSafeOutputs();
    motors.begin();
    Serial.begin(115200);

    const uint32_t t0 = millis();
    while (!Serial && (millis() - t0 < 1500)) {
        delay(10);
    }
    delay(100);

    runLedSweep(35);
    sensors.begin();
    setWifiAp(true);
    sensors.printReport(Serial);
    motors.printStatus(Serial);
    rc_link.printStatus(Serial);
    next_ctrl_us = micros();
    next_stream_us = next_ctrl_us;
}

void loop() {
    static uint32_t last_blink = 0;
    static bool led_on = true;
    if (millis() - last_blink >= 500) {
        last_blink = millis();
        led_on = !led_on;
        if (heartbeat_auto) {
            setLedBit(0, led_on);
        }
    }

    if (in_bang_cmd && (millis() - bang_start_ms >= 250)) {
        in_bang_cmd = false;
        bang_len = 0;
    }

    // Check serial commands first so emergency KILL reacts immediately.
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (in_bang_cmd) {
            if (ch == '\n' || ch == '\r') {
                bang_buf[bang_len] = '\0';
                in_bang_cmd = false;
                bang_len = 0;
                handleBangCommand(bang_buf);
            } else if (bang_len + 1 < sizeof(bang_buf)) {
                bang_buf[bang_len++] = static_cast<char>(ch);
            } else {
                in_bang_cmd = false;
                bang_len = 0;
            }
            continue;
        }
        if (ch == '!') {
            in_bang_cmd = true;
            bang_len = 0;
            bang_start_ms = millis();
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            continue;
        }
        handleSerialCommand(ch);
    }

    motors.update();
    if (motors.consumeWatchdogTriggered()) {
        disarmAll(FlightState::FAILSAFE, nullptr);
        Serial.println("[CMD] watchdog=STOP");
    }
    rc_link.poll();
    PidTuneCommand tune{};
    if (rc_link.consumeTune(tune)) {
        applyPidTune(tune);
    }
    sensors.update();

    const uint32_t now_us = micros();
    if (static_cast<int32_t>(now_us - next_ctrl_us) >= 0) {
        next_ctrl_us += CTRL_PERIOD_US;  // 100 Hz
        if (static_cast<int32_t>(now_us - next_ctrl_us) > 30000L) {
            next_ctrl_us = now_us + CTRL_PERIOD_US;
        }
        stepFlightControl();
    }

    if (static_cast<int32_t>(now_us - next_stream_us) >= 0) {
        next_stream_us += 20000UL;  // 50 Hz
        if (static_cast<int32_t>(now_us - next_stream_us) > 40000L) {
            next_stream_us = now_us + 20000UL;
        }
        if (stream_enabled) {
            emitViewerStream();
        }
        emitUdpTelemetry();
    }
}
````


### `groundstation/web/public/bridge/bridge.py`

````python
#!/usr/bin/env python3
"""
TOP/GND groundstation bridge  -  browser (WebSocket) <-> drone (UDP).  Stdlib only.

    py -3.12 bridge.py --open             real drone  192.168.4.1:14550
    py -3.12 bridge.py --open --local     mock drone  127.0.0.1:14550

The 50 Hz uplink lives HERE, in its own thread - not in the browser:
    UI alive  -> forwards the UI setpoint through the safety gate
    UI stale  -> centres roll/pitch/yaw, holds throttle, then ramps it down, then latches KILL
    always    -> z = 0 unless armed, z <= cap, finite values only, ABORT preempts + latches
"""
import argparse, asyncio, base64, csv, hashlib, json, math, os, re, select, socket, struct, threading, time, webbrowser
from datetime import datetime
from pathlib import Path
from urllib.parse import urlparse
try:
    import fcntl
except ImportError:
    fcntl = None

RC_NAME_RE = re.compile(r"edgetx|opentx|radiomaster|pocket|boxer|tx12|tx16|zorro|frsky|jumper|tbs|betafpv", re.I)
JSIOCGAXES = 0x80016A11
JSIOCGBUTTONS = 0x80016A12
JSIOCGNAME_128 = 0x80806A13

MAGIC = 0x44524F4E
RATE_HZ = 50
EVENT_REPEAT = 5            # packets per discrete event (= 100 ms)
EV_ARM, EV_TAKEOFF, EV_ABORT, EV_LAND = 4, 5, 12, 14
EVENTS = {4, 5, 8, 9, 12, 14}
UI_STALE_S = 0.25           # no UI frame for this long -> bridge failsafe
HOLD_S = 1.5                # ... hold throttle this long, then descend
DESCENT_PER_S = 0.10
CENTER_PER_S = 4.0
Z_RISE_PER_S = 3.0          # throttle may fall instantly but never step up
TLM_PORT = 14551
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css",
        ".svg": "image/svg+xml", ".json": "application/json", ".png": "image/png",
        ".py": "text/plain; charset=utf-8", ".bat": "text/plain; charset=utf-8"}


# ───────────────────────────── wire format (bit-identical to udp_link.cpp)
def crc16_ibm(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if (crc & 1) else (crc >> 1)
    return crc & 0xFFFF


def build_control_packet(seq: int, x: float, y: float, z: float, yaw: float, mode: int) -> bytes:
    ts = int(time.time() * 1000) & 0xFFFFFFFF
    body = struct.pack("<IHIffffB", MAGIC, seq & 0xFFFF, ts, x, y, z, yaw, mode & 0xFF)
    return body + struct.pack("<H", crc16_ibm(body + b"\x00\x00"))


TUNE_MAGIC = 0x54554E45  # "TUNE"
TUNE_STRUCT = struct.Struct("<IH10f")  # 46 bytes + 2-byte CRC16 = 48 bytes


def build_tune_packet(
    seq: int,
    kp_angle: float,
    rp_kp: float,
    rp_ki: float,
    rp_kd: float,
    rp_d_cutoff_hz: float,
    yaw_kp: float,
    yaw_ki: float,
    max_angle_deg: float,
    max_throttle: float,
    idle_spin: float,
) -> bytes:
    body = TUNE_STRUCT.pack(
        TUNE_MAGIC, seq & 0xFFFF,
        kp_angle, rp_kp, rp_ki, rp_kd, rp_d_cutoff_hz,
        yaw_kp, yaw_ki, max_angle_deg, max_throttle, idle_spin,
    )
    return body + struct.pack("<H", crc16_ibm(body + b"\x00\x00"))


TELEM_MAGIC = 0x54454C4D  # "TELM"
TELEM_STRUCT = struct.Struct("<I H I 4f 3f 3f 4f 4H B B H H")  # 80 bytes


def decode_telemetry(data: bytes):
    """Decode the 80-byte binary TELM packet defined in docs/PROTOCOL.md (UDP 14551)."""
    if len(data) != TELEM_STRUCT.size:
        return None
    fields = TELEM_STRUCT.unpack(data)
    if fields[0] != TELEM_MAGIC:
        return None
    if fields[-1] != crc16_ibm(data[:78] + b"\x00\x00"):
        return None
    if not all(math.isfinite(v) for v in fields[3:17]):
        return None
    gx_dps, gy_dps, gz_dps = fields[7], fields[8], fields[9]
    roll_deg, pitch_deg, yaw_deg = fields[10], fields[11], fields[12]
    baro_alt_m, baro_temp_c, batt_v, curr_a = fields[13], fields[14], fields[15], fields[16]
    m1_us, m2_us, m3_us, m4_us = fields[17], fields[18], fields[19], fields[20]
    state, flags, rc_rx_pps = fields[21], fields[22], fields[23]
    return {
        "state": state,
        "vbat": round(batt_v, 2),
        "curr": round(curr_a, 2),
        "roll": round(roll_deg, 1),
        "pitch": round(pitch_deg, 1),
        "yaw": round(yaw_deg, 1),
        "gx": round(gx_dps, 1),
        "gy": round(gy_dps, 1),
        "gz": round(gz_dps, 1),
        "alt": round(baro_alt_m, 2),
        "temp": round(baro_temp_c, 1),
        "m1": m1_us,
        "m2": m2_us,
        "m3": m3_us,
        "m4": m4_us,
        "flags": flags,
        "rx_pps": rc_rx_pps,
    }


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def fin(v):
    try:
        v = float(v)
    except (TypeError, ValueError):
        return 0.0
    return v if math.isfinite(v) else 0.0


def toward(v, t, d):
    return min(t, v + d) if v < t else max(t, v - d)


# ───────────────────────────── laptop CSV flight logger (V3 MicroSD slot is broken)
class FlightLog:
    COLS = [
        "t_iso", "t_s", "seq", "x", "y", "z", "yaw", "mode", "armed", "killed", "failsafe", "tlm_hex",
        "tlm_state", "vbat", "curr", "roll", "pitch", "yaw_deg", "alt", "temp", "m1", "m2", "m3", "m4",
        "flags", "rx_pps",
    ]

    def __init__(self):
        self.f = self.w = self.name = None
        self.n = 0

    def set(self, on: bool):
        if on and not self.f:
            d = Path.cwd() / "logs"
            d.mkdir(exist_ok=True)
            p = d / datetime.now().strftime("flight_%Y%m%d_%H%M%S.csv")
            self.f = open(p, "w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(self.COLS)
            self.name, self.n = p.name, 0
        elif not on and self.f:
            self.f.close()
            self.f = self.w = self.name = None

    def row(self, *r):
        if self.w:
            self.w.writerow(r)
            self.n += 1
            if self.n % 25 == 0:
                self.f.flush()


# ───────────────────────────── native Linux RC USB joystick reader (bypasses browser evdev remapping)
class RcHidReader:
    def __init__(self):
        self.lock = threading.Lock()
        self.name = None
        self.axes = []
        self.stop = threading.Event()

    def snapshot(self):
        with self.lock:
            if self.name is None or len(self.axes) < 4:
                return None
            return {"name": self.name, "ch": list(self.axes[:8])}

    def _probe(self):
        if fcntl is None:
            return None
        for idx in range(8):
            path = f"/dev/input/js{idx}"
            if not os.path.exists(path):
                continue
            fd = None
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
                n_axes = struct.unpack("B", fcntl.ioctl(fd, JSIOCGAXES, b"\x00"))[0]
                _n_btns = struct.unpack("B", fcntl.ioctl(fd, JSIOCGBUTTONS, b"\x00"))[0]
                buf = bytearray(128)
                fcntl.ioctl(fd, JSIOCGNAME_128, buf)
                name = bytes(buf).split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
                if n_axes >= 4 and RC_NAME_RE.search(name):
                    return fd, path, name, n_axes
                os.close(fd)
            except OSError:
                if fd is not None:
                    try:
                        os.close(fd)
                    except OSError:
                        pass
        return None

    def run(self):
        if fcntl is None:
            return
        while not self.stop.is_set():
            found = self._probe()
            if not found:
                time.sleep(0.5)
                continue
            fd, path, name, n_axes = found
            axes = [0.0] * max(8, n_axes)
            with self.lock:
                self.name = name
                self.axes = list(axes[:8])
            print(f"\n[gs] RC HID connected: {name} ({n_axes} axes, {path})", flush=True)
            try:
                while not self.stop.is_set():
                    r, _, _ = select.select([fd], [], [], 0.1)
                    if not r:
                        continue
                    data = os.read(fd, 8 * 64)
                    if not data:
                        break
                    changed = False
                    for i in range(0, len(data) - (len(data) % 8), 8):
                        _ts, val, typ, num = struct.unpack("IhBB", data[i:i + 8])
                        if (typ & ~0x80) == 2 and num < len(axes):
                            axes[num] = round(clamp(val / 32767.0, -1.0, 1.0), 4)
                            changed = True
                    if changed:
                        with self.lock:
                            self.axes = list(axes[:8])
            except OSError:
                pass
            finally:
                try:
                    os.close(fd)
                except OSError:
                    pass
                with self.lock:
                    self.name = None
                    self.axes = []
                print(f"\n[gs] RC HID disconnected: {name}", flush=True)


# ───────────────────────────── 50 Hz uplink core
class Core:
    def __init__(self, host, port, cap, land_on_loss):
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.bind(("0.0.0.0", TLM_PORT))
        except OSError as e:
            print(f"[gs] WARNING: could not bind UDP {TLM_PORT} ({e}) - telemetry may be blocked by firewall")
        self.sock.setblocking(False)
        self.target, self.cap, self.land_on_loss = (host, port), cap, land_on_loss
        self.ui, self.armed, self.ui_t = [0.0] * 4, False, -1e9
        self.killed, self.ev_id, self.ev_left = False, 0, 0
        self.out, self.seq, self.fs, self.fs_land = [0.0] * 4, 0, "IDLE", False
        self.sent = self.err = 0
        self.last_err, self.hz, self.jit = "", float(RATE_HZ), 0.0
        self.last_pkt, self.last_mode = b"", 0
        self.log = FlightLog()
        self.tlm_n, self.tlm_t, self.tlm_hex, self.tlm = 0, 0.0, "", None
        self.pid_seq = 0
        self.pid_last = None
        self.rc_hid = RcHidReader()
        self.stop = threading.Event()
        self.sid = int(time.time() * 1000) & 0xFFFFFF           # lets the UI detect a bridge restart

    # --- called from the UI (asyncio thread)
    def set_ctl(self, m):
        v = [fin(m.get(k)) for k in ("x", "y", "z", "yaw")]
        with self.lock:
            self.ui, self.armed, self.ui_t = v, bool(m.get("armed")), time.perf_counter()

    def fire(self, ev):
        if ev not in EVENTS:
            return
        with self.lock:
            if ev == EV_ABORT:                                  # preempts everything, latches
                self.killed, self.armed = True, False
                self.out[2] = 0.0
                self.ev_id, self.ev_left = ev, EVENT_REPEAT
                return
            if self.ev_id == EV_ABORT and self.ev_left > 0:
                return                                          # nothing overrides a pending ABORT
            if ev == EV_ARM:
                if self.ui[2] > 0.02:
                    return                                      # never arm with throttle up
                self.killed = False                             # the only way out of the kill latch
            elif ev == EV_TAKEOFF and (self.killed or not self.armed):
                return
            self.ev_id, self.ev_left = ev, EVENT_REPEAT

    def configure(self, m):
        with self.lock:
            if "cap" in m:
                self.cap = clamp(fin(m["cap"]), 0.1, 1.0)
            if "host" in m and not self.armed:                  # never retarget while armed
                try:
                    host, port = str(m["host"]).strip(), int(m.get("port", 14550))
                    socket.inet_aton(host)
                    if 0 < port < 65536:
                        self.target = (host, port)
                except (OSError, ValueError):
                    pass
            if "log" in m:
                self.log.set(bool(m["log"]))

    def send_pid(self, m):
        with self.lock:
            p = (
                clamp(fin(m.get("kp_angle", 4.5)), 0.5, 12.0),
                clamp(fin(m.get("rp_kp", 0.0010)), 0.0, 0.01),
                clamp(fin(m.get("rp_ki", 0.0006)), 0.0, 0.01),
                clamp(fin(m.get("rp_kd", 0.000045)), 0.0, 0.001),
                clamp(fin(m.get("rp_d_cutoff_hz", 20.0)), 5.0, 45.0),
                clamp(fin(m.get("yaw_kp", 0.0030)), 0.0, 0.02),
                clamp(fin(m.get("yaw_ki", 0.0015)), 0.0, 0.02),
                clamp(fin(m.get("max_angle_deg", 25.0)), 5.0, 45.0),
                clamp(fin(m.get("max_throttle", 0.72)), 0.15, 0.72),
                clamp(fin(m.get("idle_spin", 0.05)), 0.04, 0.15),
            )
            self.pid_seq = (self.pid_seq + 1) & 0xFFFF
            seq = self.pid_seq
            self.pid_last = p
            target = self.target
        pkt = build_tune_packet(seq, *p)
        for _ in range(3):
            try:
                self.sock.sendto(pkt, target)
            except OSError as e:
                with self.lock:
                    self.err += 1
                    self.last_err = str(e)
                break
            time.sleep(0.005)
        print(f"\n[gs] PID -> {target[0]}:{target[1]} seq={seq} ang={p[0]:.2f} rp=({p[1]:.5f},{p[2]:.5f},{p[3]:.6f}@{p[4]:.0f}Hz) yaw=({p[5]:.5f},{p[6]:.5f}) maxA={p[7]:.0f} cap={p[8]:.2f} idle={p[9]:.2f}", flush=True)

    def snapshot(self):
        with self.lock:
            return {"t": "st", "sid": self.sid, "seq": self.seq, "hz": round(self.hz, 2), "jit": round(self.jit, 2),
                    "sent": self.sent, "err": self.err, "errmsg": self.last_err,
                    "host": self.target[0], "port": self.target[1], "cap": self.cap, "fs": self.fs,
                    "armed": self.armed, "killed": self.killed, "mode": self.last_mode,
                    "hex": self.last_pkt.hex(), "log": self.log.name, "rows": self.log.n,
                    "pid_seq": self.pid_seq,
                    "rc": self.rc_hid.snapshot(),
                    "tlm": {"n": self.tlm_n, "hex": self.tlm_hex, "data": self.tlm,
                            "age": round(time.perf_counter() - self.tlm_t, 2) if self.tlm_n else None}}

    # --- uplink thread
    def tick(self, now, dt):
        with self.lock:
            x, y, z, yaw = self.out
            age = now - self.ui_t
            flying = self.armed and not self.killed
            if age <= UI_STALE_S:
                self.fs, self.fs_land = "OK", False
                x, y, zt, yaw = self.ui
                z = min(zt, z + Z_RISE_PER_S * dt) if flying else 0.0
            else:                                               # UI frozen / closed / crashed
                x, y, yaw = (toward(v, 0.0, CENTER_PER_S * dt) for v in (x, y, yaw))
                if not flying:
                    self.fs, z = "IDLE", 0.0
                elif age <= UI_STALE_S + HOLD_S:
                    self.fs = "HOLD"
                else:
                    self.fs = "DESCEND"
                    z = max(0.0, z - DESCENT_PER_S * dt)
                    if self.land_on_loss and not self.fs_land and self.ev_left == 0:
                        self.fs_land, self.ev_id, self.ev_left = True, EV_LAND, EVENT_REPEAT
                    if z <= 0.0:                                # descent finished -> deterministic end state
                        self.killed, self.armed = True, False
                        self.ev_id, self.ev_left = EV_ABORT, EVENT_REPEAT
            x, y, yaw = (clamp(fin(v), -1.0, 1.0) for v in (x, y, yaw))
            z = clamp(fin(z), 0.0, self.cap)
            if self.killed or not self.armed or (self.ev_left > 0 and self.ev_id == EV_ARM):
                z = 0.0                                         # disarmed interlock, last word (+ z = 0 on every ARM packet)
            self.out = [x, y, z, yaw]
            mode = 0
            if self.ev_left > 0:
                mode, self.ev_left = self.ev_id, self.ev_left - 1
            seq = self.seq
            pkt = build_control_packet(seq, x, y, z, yaw, mode)
            self.seq = (seq + 1) & 0xFFFF
            self.last_pkt, self.last_mode = pkt, mode
            target, row = self.target, None
            if self.log.w:
                t = self.tlm
                t_cols = (
                    (t["state"], t["vbat"], t["curr"], t["roll"], t["pitch"], t["yaw"],
                     t["alt"], t["temp"], t["m1"], t["m2"], t["m3"], t["m4"], t["flags"], t["rx_pps"])
                    if t else ("",) * 14
                )
                row = (datetime.now().isoformat(timespec="milliseconds"), f"{now:.4f}", seq, f"{x:.4f}", f"{y:.4f}",
                       f"{z:.4f}", f"{yaw:.4f}", mode, int(self.armed), int(self.killed), self.fs, self.tlm_hex, *t_cols)
        try:
            self.sock.sendto(pkt, target)
            self.sent += 1
        except OSError as e:                                    # e.g. not on the drone's Wi-Fi yet - keep ticking
            self.err += 1
            self.last_err = str(e)
        while True:                                             # drain telemetry on the same 14551 socket (Windows firewall friendly)
            try:
                data, _ = self.sock.recvfrom(512)
            except (BlockingIOError, OSError):
                break
            decoded = decode_telemetry(data)
            with self.lock:
                self.tlm_n += 1
                self.tlm_t = time.perf_counter()
                self.tlm_hex = data[:64].hex()
                if decoded is not None:
                    self.tlm = decoded
        if row:
            with self.lock:
                self.log.row(*row)

    def run(self):
        period = 1.0 / RATE_HZ
        nxt = last = time.perf_counter()
        dev = 0.0
        while not self.stop.is_set():
            now = time.perf_counter()
            dt, last = now - last, now
            if 0.005 < dt < 1:
                self.hz += 0.05 * (1.0 / dt - self.hz)
                dev = max(dev * 0.98, abs(dt - period))
                self.jit = dev * 1000
            self.tick(now, min(dt, 0.1))
            nxt += period
            if nxt < time.perf_counter() - period:              # laptop slept: resync, never burst
                nxt = time.perf_counter() + period
            while True:                                         # absolute deadline: sleep, then spin the last 2 ms
                rem = nxt - time.perf_counter()
                if rem <= 0:
                    break
                time.sleep(rem - 0.0015 if rem > 0.002 else 0)


# ───────────────────────────── minimal RFC 6455 WebSocket + static file server
def ws_frame(payload: bytes, op: int = 1) -> bytes:
    n = len(payload)
    head = bytes([0x80 | op, n]) if n < 126 else bytes([0x80 | op, 126]) + struct.pack(">H", n)
    return head + payload


async def ws_read(r):
    b0, b1 = await r.readexactly(2)
    n = b1 & 0x7F
    if n == 126:
        n = struct.unpack(">H", await r.readexactly(2))[0]
    elif n == 127:
        n = struct.unpack(">Q", await r.readexactly(8))[0]
    if n > 65536:
        raise ValueError("frame too large")
    mask = await r.readexactly(4) if b1 & 0x80 else None
    data = await r.readexactly(n)
    if mask:
        data = bytes(c ^ mask[i & 3] for i, c in enumerate(data))
    return b0 & 0x0F, data


def find_web():
    here = Path(__file__).resolve().parent
    for p in (here.parent.parent / "dist", here.parent, Path.cwd() / "dist"):
        if (p / "index.html").is_file():
            return p.resolve()
    return None


async def amain(args):
    host, _, port = ("127.0.0.1:14550" if args.local else args.target).partition(":")
    core = Core(host, int(port or 14550), clamp(args.cap, 0.1, 1.0), args.land_on_loss)
    core.log.set(args.log)
    threading.Thread(target=core.run, name="uplink-50hz", daemon=True).start()
    threading.Thread(target=core.rc_hid.run, name="rc-hid", daemon=True).start()
    web, client = find_web(), {"w": None}

    def origin_ok(origin):
        if not origin or "*" in args.origin or origin in args.origin:
            return True
        return (urlparse(origin).hostname or "") in ("127.0.0.1", "localhost", "::1")

    async def handle(reader, writer):
        try:
            head = (await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 5)).decode("latin1").split("\r\n")
            path = (head[0].split(" ") + ["/"])[1]
            hdr = {k.strip().lower(): v.strip() for k, _, v in (ln.partition(":") for ln in head[1:] if ln)}
            if hdr.get("upgrade", "").lower() != "websocket":
                body, ctype, status = b"not found", "text/plain", "404 Not Found"
                if not web:
                    body, status = b"UI not built: run  npm install && npm run build  (bridge is running)", "200 OK"
                else:
                    f = (web / (path.split("?")[0].lstrip("/") or "index.html")).resolve()
                    if f.is_file() and web in f.parents:
                        body, ctype, status = f.read_bytes(), MIME.get(f.suffix.lower(), "application/octet-stream"), "200 OK"
                writer.write(f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {len(body)}\r\n"
                             f"Cache-Control: no-store\r\nConnection: close\r\n\r\n".encode() + body)
                await writer.drain()
                return
            if not origin_ok(hdr.get("origin", "")):
                print(f"\n[gs] rejected UI from origin {hdr.get('origin')} (allow with --origin)")
                writer.write(b"HTTP/1.1 403 Forbidden\r\nContent-Length: 0\r\n\r\n")
                return
            acc = base64.b64encode(hashlib.sha1((hdr.get("sec-websocket-key", "") + WS_GUID).encode()).digest()).decode()
            writer.write(f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                         f"Sec-WebSocket-Accept: {acc}\r\n\r\n".encode())
            old, client["w"] = client["w"], writer              # one pilot: newest UI wins
            if old:
                try:
                    old.write(ws_frame(struct.pack(">H", 4000) + b"superseded", op=8))
                except Exception:
                    pass
                old.close()
            while True:
                op, data = await ws_read(reader)
                if op == 8:
                    break
                if op == 9:
                    writer.write(ws_frame(data, 0xA))
                if op != 1:
                    continue
                m = json.loads(data)
                t = m.get("t")
                if t == "ctl":
                    core.set_ctl(m)
                elif t == "ev":
                    core.fire(int(m.get("id", 0)))
                elif t == "cfg":
                    core.configure(m)
                elif t == "pid":
                    core.send_pid(m)
        except (asyncio.IncompleteReadError, asyncio.TimeoutError, asyncio.LimitOverrunError, ConnectionError, ValueError, OSError):
            pass
        finally:
            if client["w"] is writer:
                client["w"] = None                              # -> UI frames stop -> failsafe takes over
            writer.close()

    async def status():
        n = 0
        while True:
            await asyncio.sleep(0.02)
            w, n = client["w"], n + 1
            if w and w.transport.get_write_buffer_size() < 65536:
                try:
                    w.write(ws_frame(json.dumps(core.snapshot()).encode()))
                except Exception:
                    pass
            if n % 20 == 0:
                state = "KILLED" if core.killed else "ARMED" if core.armed else "SAFE"
                print(f"\r[gs] TX {core.hz:5.1f} Hz  seq {core.seq:5d}  -> {core.target[0]}:{core.target[1]}  "
                      f"UI {'on ' if w else 'off'}  {core.fs:7s}  {state:6s}  z {core.out[2]:.2f}  err {core.err}   ", end="", flush=True)

    server = await asyncio.start_server(handle, args.bind, args.port)
    url = f"http://127.0.0.1:{args.port}/"
    print(f"[gs] uplink  50 Hz -> {core.target[0]}:{core.target[1]}   cap {core.cap:.0%}\n[gs] UI      {url if web else '(not built)'}"
          f"\n[gs] socket  ws://127.0.0.1:{args.port}/ws\n[gs] Ctrl+C to stop\n")
    if args.open and web:
        webbrowser.open(url)
    try:
        await asyncio.gather(server.serve_forever(), status())
    finally:
        core.stop.set()
        core.rc_hid.stop.set()
        core.log.set(False)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="TOP/GND groundstation bridge")
    ap.add_argument("--target", default="192.168.4.1:14550", help="drone ip:port")
    ap.add_argument("--local", action="store_true", help="shortcut for --target 127.0.0.1:14550 (mock drone)")
    ap.add_argument("--port", type=int, default=8765, help="HTTP/WebSocket port")
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--cap", type=float, default=0.70, help="throttle cap 0.1..1.0")
    ap.add_argument("--log", action="store_true", help="start CSV logging immediately (./logs)")
    ap.add_argument("--land-on-loss", action="store_true", help="also send LAND_CMD when the UI-loss descent starts")
    ap.add_argument("--origin", action="append", default=[], help="extra allowed UI origin, or *")
    ap.add_argument("--open", action="store_true", help="open the UI in the browser")
    try:
        asyncio.run(amain(ap.parse_args()))
    except KeyboardInterrupt:
        print("\n[gs] stopped")
````


### `groundstation/web/src/core/protocol.ts`

````typescript
// Uplink wire format — bit-identical to firmware udp_link.cpp
// <I H I f f f f B H> little-endian, packed, 29 bytes.

export const MAGIC = 0x44524f4e; // "DRON"
export const PACKET_LEN = 29;
export const EVENT_REPEAT = 5; // 5 packets @ 50 Hz = 100 ms

export const EV = { NONE: 0, ARM: 4, TAKEOFF: 5, STAB: 8, ALT: 9, ABORT: 12, LAND: 14 } as const;

export function crc16(data: Uint8Array): number {
  let crc = 0xffff;
  for (let i = 0; i < data.length; i++) {
    crc ^= data[i];
    for (let b = 0; b < 8; b++) crc = crc & 1 ? (crc >>> 1) ^ 0xa001 : crc >>> 1;
  }
  return crc & 0xffff;
}

export function buildPacket(seq: number, tsMs: number, x: number, y: number, z: number, yaw: number, mode: number): Uint8Array {
  const u = new Uint8Array(PACKET_LEN);
  const v = new DataView(u.buffer);
  v.setUint32(0, MAGIC, true);
  v.setUint16(4, seq & 0xffff, true);
  v.setUint32(6, tsMs >>> 0, true);
  v.setFloat32(10, x, true);
  v.setFloat32(14, y, true);
  v.setFloat32(18, z, true);
  v.setFloat32(22, yaw, true);
  v.setUint8(26, mode & 0xff);
  v.setUint16(27, crc16(u), true); // CRC over all 29 bytes with [27:29] = 0
  return u;
}

/** Local packetizer — used for the in-browser preview when no bridge is attached.
 *  Mirrors the bridge: wrapping seq, 5× event repeat, ABORT preempts everything. */
export class Packetizer {
  seq = 0;
  private evId = 0;
  private evLeft = 0;

  fire(id: number) {
    if (id !== EV.ABORT && this.evId === EV.ABORT && this.evLeft > 0) return;
    this.evId = id;
    this.evLeft = EVENT_REPEAT;
  }

  next(x: number, y: number, z: number, yaw: number) {
    const mode = this.evLeft > 0 ? this.evId : 0;
    if (this.evLeft > 0) this.evLeft--;
    const seq = this.seq;
    this.seq = (seq + 1) & 0xffff;
    return { bytes: buildPacket(seq, Date.now() % 0x100000000, x, y, z, yaw, mode), seq, mode };
  }
}

export function hexToBytes(hex: string): Uint8Array {
  const out = new Uint8Array(hex.length >> 1);
  for (let i = 0; i < out.length; i++) out[i] = parseInt(hex.substr(i * 2, 2), 16);
  return out;
}
````


### `groundstation/web/src/core/link.ts`

````typescript
// WebSocket link to bridge.py. The bridge owns the 50 Hz UDP clock; the UI only feeds it setpoints.
import { hexToBytes } from './protocol';

export interface TelemetryData {
  state: number;
  vbat: number;
  curr: number;
  roll: number;
  pitch: number;
  yaw: number;
  gx: number;
  gy: number;
  gz: number;
  alt: number;
  temp: number;
  m1: number;
  m2: number;
  m3: number;
  m4: number;
  flags: number;
  rx_pps: number;
}

export interface BridgeStatus {
  sid: number;
  seq: number;
  hz: number;
  jit: number;
  sent: number;
  err: number;
  errmsg: string;
  host: string;
  port: number;
  cap: number;
  fs: 'OK' | 'HOLD' | 'DESCEND' | 'IDLE';
  armed: boolean;
  killed: boolean;
  mode: number;
  hex: string;
  log: string | null;
  rows: number;
  pid_seq?: number;
  rc?: { name: string; ch: number[] } | null;
  // Downlink (UDP 14551) decoded by decode_telemetry() in bridge.py.
  tlm: { n: number; age: number | null; hex: string; data: TelemetryData | null };
}

export function liveTlm(): TelemetryData | null {
  const tlm = link.up ? link.st?.tlm : null;
  if (!tlm || !tlm.data || tlm.age === null || tlm.age >= 0.6) return null;
  return tlm.data;
}

const override = typeof location !== 'undefined' ? new URLSearchParams(location.search).get('bridge') : null;

export const link = {
  url: `ws://${override || '127.0.0.1:8765'}/ws`,
  up: false,
  everUp: false,
  superseded: false,
  st: null as BridgeStatus | null,
  bytes: null as Uint8Array | null,
  rxAt: 0,
  ws: null as WebSocket | null,
  onChange: (() => {}) as () => void,
  hello: (() => ({})) as () => object,

  send(o: object) {
    const w = this.ws;
    if (this.up && w && w.readyState === 1) w.send(JSON.stringify(o));
  },

  drop() {
    try {
      this.ws?.close();
    } catch {
      /* ignore */
    }
  },

  connect() {
    let ws: WebSocket;
    try {
      ws = new WebSocket(this.url);
    } catch {
      setTimeout(() => this.connect(), 3000);
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.up = true;
      this.everUp = true;
      this.superseded = false;
      this.st = null; // wait for a fresh status before trusting anything
      this.rxAt = performance.now();
      this.send({ t: 'cfg', ...this.hello() });
      this.onChange();
    };
    ws.onmessage = (e) => {
      try {
        const m = JSON.parse(e.data as string);
        if (m.t === 'st') {
          this.st = m as BridgeStatus;
          this.bytes = hexToBytes(m.hex);
          this.rxAt = performance.now();
        }
      } catch {
        /* ignore malformed frame */
      }
    };
    ws.onerror = () => ws.close();
    ws.onclose = (ev) => {
      const was = this.up;
      this.up = false;
      this.ws = null;
      if (ev.code === 4000) {
        this.superseded = true;
        this.onChange();
        return;
      }
      if (was) this.onChange();
      setTimeout(() => this.connect(), 1200);
    };
  },
};
````


### `groundstation/web/src/core/engine.ts`

````typescript
// Control engine — 100 Hz, independent of rendering.
// input (pad + keyboard) → shaping → throttle model → arm state machine → interlock → link
import { EV, Packetizer } from './protocol';
import { link } from './link';

export type Arm = 'SAFE' | 'ARMED' | 'KILLED';
export type ThrMode = 'DIRECT' | 'HOLD';

const clamp = (v: number, a: number, b: number) => (v < a ? a : v > b ? b : v);
const toward = (v: number, t: number, d: number) => (v < t ? Math.min(t, v + d) : Math.max(t, v - d));
const fin = (v: number) => (Number.isFinite(v) ? v : 0);
const r4 = (v: number) => Math.round(v * 1e4) / 1e4;

// ───────────────────────── RC channel map & settings (persisted)
export interface RcAxisBind { ch: number; inv: boolean }
export interface RcMap {
  roll: RcAxisBind;
  pitch: RcAxisBind;
  thr: RcAxisBind;
  yaw: RcAxisBind;
  arm: RcAxisBind;
}
export type RcRole = keyof RcMap;

export const RC_PRESETS: Record<'AETR' | 'TAER', RcMap> = {
  AETR: {
    roll: { ch: 0, inv: false },
    pitch: { ch: 1, inv: false },
    thr: { ch: 2, inv: false },
    yaw: { ch: 3, inv: false },
    arm: { ch: 4, inv: false },
  },
  TAER: {
    thr: { ch: 0, inv: false },
    roll: { ch: 1, inv: false },
    pitch: { ch: 2, inv: false },
    yaw: { ch: 3, inv: false },
    arm: { ch: 4, inv: false },
  },
};

const cloneRcMap = (m: RcMap): RcMap => ({
  roll: { ...m.roll },
  pitch: { ...m.pitch },
  thr: { ...m.thr },
  yaw: { ...m.yaw },
  arm: { ...m.arm },
});

const DEF = {
  cap: 0.7, dz: 0.1, expo: 0.4, kb: 0.6, grace: 2,
  descent: true, invR: false, invP: false, invY: false, sound: true,
  rcArm: false,
  rcMap: cloneRcMap(RC_PRESETS.AETR),
};
export type Cfg = typeof DEF;
const KEY = 'topgnd.gs.v1';
export const cfg: Cfg = { ...DEF, rcMap: cloneRcMap(RC_PRESETS.AETR) };
try {
  const saved = JSON.parse(localStorage.getItem(KEY) || '{}');
  Object.assign(cfg, saved);
  if (saved?.rcMap && typeof saved.rcMap === 'object') {
    cfg.rcMap = {
      roll: { ...RC_PRESETS.AETR.roll, ...saved.rcMap.roll },
      pitch: { ...RC_PRESETS.AETR.pitch, ...saved.rcMap.pitch },
      thr: { ...RC_PRESETS.AETR.thr, ...saved.rcMap.thr },
      yaw: { ...RC_PRESETS.AETR.yaw, ...saved.rcMap.yaw },
      arm: { ...RC_PRESETS.AETR.arm, ...saved.rcMap.arm },
    };
  } else {
    cfg.rcMap = cloneRcMap(RC_PRESETS.AETR);
  }
} catch {
  /* defaults */
}
export function setRcMap(next: RcMap) {
  setCfg({ rcMap: cloneRcMap(next) });
}
export function setRcBind(role: RcRole, patch: Partial<RcAxisBind>) {
  setCfg({ rcMap: { ...cloneRcMap(cfg.rcMap), [role]: { ...cfg.rcMap[role], ...patch } } });
}
export function setCfg(p: Partial<Cfg>) {
  Object.assign(cfg, p);
  cfg.cap = clamp(Math.round(fin(cfg.cap) * 100) / 100, 0.1, 1);
  try {
    localStorage.setItem(KEY, JSON.stringify(cfg));
  } catch {
    /* private mode */
  }
  if ('cap' in p) link.send({ t: 'cfg', cap: cfg.cap });
  bump();
}

// ───────────────────────── live state (mutated in place, read by the 60 fps render loop)
export const S = {
  arm: 'SAFE' as Arm,
  thrMode: 'DIRECT' as ThrMode,
  fltMode: 'STAB' as 'STAB' | 'ALT',
  pad: {
    on: false, lost: false, lostAt: 0, id: '', gain: 0,
    lx: 0, ly: 0, rx: 0, ry: 0, lt: 0, rt: 0, bits: 0, prev: 0,
    rc: false,
    src: 'NONE' as 'NONE' | 'OS_RC' | 'WEB_RC' | 'XBOX',
    axes: [] as number[],
    bindTarget: null as RcRole | null,
  },
  raw: { roll: 0, pitch: 0, yaw: 0, climb: 0, thr: 0, fine: 0 }, // shaped pilot input, before the interlock
  out: { x: 0, y: 0, z: 0, yaw: 0 }, // exactly what goes on the wire
  hold: 0,
  pickup: false, // DIRECT engaged mid-flight: frozen until the trigger matches
  autoHold: false, // HOLD was forced by a controller loss
  fs: 'OK' as 'OK' | 'HOLD' | 'DESCEND',
  fsCancel: false,
  armProg: 0,
  armDeny: 0,
  uiArm: false,
  chk: { thr: true, ctr: true },
  focus: true,
  hidden: false,
  kbActive: false,
  legend: false,
  target: { host: '192.168.4.1', port: 14550 },
  tx: { bytes: new Uint8Array(29) as Uint8Array, seq: 0, mode: 0, hz: 0 },
  evAt: 0,
  log: [] as { t: number; label: string; id: number }[],
};

let ver = 0;
const subs = new Set<() => void>();
export const bump = () => {
  ver++;
  subs.forEach((f) => f());
};
export const subscribe = (f: () => void) => {
  subs.add(f);
  return () => {
    subs.delete(f);
  };
};
export const version = () => ver;

// ───────────────────────── audio cues
let ac: AudioContext | null = null;
export function beep(f: number, ms = 90, n = 1) {
  if (!cfg.sound) return;
  try {
    ac ??= new AudioContext();
    if (ac.state === 'suspended') void ac.resume();
    for (let i = 0; i < n; i++) {
      const o = ac.createOscillator();
      const g = ac.createGain();
      const t = ac.currentTime + (i * (ms + 70)) / 1000;
      o.type = 'square';
      o.frequency.value = f;
      g.gain.setValueAtTime(0.045, t);
      g.gain.exponentialRampToValueAtTime(0.0001, t + ms / 1000);
      o.connect(g).connect(ac.destination);
      o.start(t);
      o.stop(t + ms / 1000);
    }
  } catch {
    /* audio is optional */
  }
}

// ───────────────────────── events
const pk = new Packetizer();
function note(label: string, id = 0) {
  S.log.unshift({ t: Date.now(), label, id });
  if (S.log.length > 7) S.log.length = 7;
  bump();
}
function fire(id: number, label: string) {
  pk.fire(id);
  link.send({ t: 'ev', id }); // bridge repeats it across 5 packets
  S.evAt = performance.now();
  note(label, id);
}

let armLatch = false;
let armedAt = 0;
let armSid: number | null = null;

/** Instant kill. Always allowed, from any state, any input. */
export function kill(why: string) {
  S.arm = 'KILLED';
  S.hold = 0;
  S.pickup = false;
  S.out.z = 0;
  S.fs = 'OK';
  S.armProg = 0;
  armLatch = true;
  fire(EV.ABORT, `KILL · ${why}`);
  link.send({ t: 'ctl', x: 0, y: 0, z: 0, yaw: 0, armed: false });
  beep(140, 280);
}

function armAction(now: number) {
  if (S.arm === 'KILLED') {
    S.arm = 'SAFE';
    note('LATCH RESET');
    beep(520, 60);
  } else if (S.arm === 'SAFE') {
    S.arm = 'ARMED';
    S.hold = 0;
    S.pickup = false;
    S.fs = 'OK';
    S.autoHold = false;
    armedAt = now;
    armSid = link.up && link.st ? link.st.sid : null;
    fire(EV.ARM, 'ARM');
    beep(660, 70, 2);
  } else {
    S.arm = 'SAFE';
    fire(EV.ABORT, 'DISARM'); // the firmware's only disarm command
    beep(330, 120);
  }
}

export function cmd(c: 'TAKEOFF' | 'LAND' | 'STAB' | 'ALT' | 'FLT') {
  if (c === 'FLT') c = S.fltMode === 'STAB' ? 'ALT' : 'STAB';
  if (c === 'TAKEOFF' || c === 'LAND') {
    if (S.arm !== 'ARMED') return;
    fire(c === 'TAKEOFF' ? EV.TAKEOFF : EV.LAND, c);
  } else {
    S.fltMode = c;
    fire(c === 'STAB' ? EV.STAB : EV.ALT, c === 'STAB' ? 'STABILIZE' : 'ALT HOLD');
  }
}

/** Bumpless throttle-model switch. → HOLD captures the live value. → DIRECT mid-flight waits for the trigger to match. */
export function setThrMode(m: ThrMode) {
  if (m === S.thrMode) return;
  S.hold = S.out.z;
  S.pickup = m === 'DIRECT' && S.arm === 'ARMED' && S.out.z > 0.02;
  S.thrMode = m;
  S.autoHold = false;
  note(m === 'HOLD' ? 'THR HOLD' : 'THR DIRECT');
}

export function setTarget(host: string, port: number) {
  if (S.arm === 'ARMED') return;
  S.target = { host, port };
  link.send({ t: 'cfg', host, port });
  bump();
}
export const setLog = (on: boolean) => link.send({ t: 'cfg', log: on });
export const armHold = (on: boolean) => {
  S.uiArm = on;
};

// ───────────────────────── gamepad (hot-plug safe, OS HID RC > browser RC > standard Xbox)
const RC_ID_RE = /edgetx|opentx|radiomaster|frsky|tbs|jumper|betafpv|tx12|tx16|boxer|pocket|zorro/i;
let rcCh5SeenLow = false;
let bindBase: number[] = [];

export function startRcBind(role: RcRole | null) {
  if (role !== null && S.arm === 'ARMED') return;
  S.pad.bindTarget = role;
  bindBase = role !== null ? [...S.pad.axes] : [];
  bump();
}

const cleanName = (s: string, fallback: string) => s.replace(/\s*\(.*\)\s*/g, '').trim() || fallback;

function padLost(now: number) {
  const P = S.pad;
  P.on = false;
  P.lost = true;
  P.lostAt = now;
  P.lx = P.ly = P.rx = P.ry = P.lt = P.rt = 0; // contributions vanish; outputs slew to centre
  P.bits = P.prev = 0;
  P.gain = 0;
  P.rc = false;
  P.src = 'NONE';
  P.axes = [];
  P.bindTarget = null;
  rcCh5SeenLow = false;
  if (S.arm === 'ARMED') {
    if (S.thrMode === 'DIRECT' && kb.thr < 0.001) {
      S.hold = S.out.z; // freeze throttle exactly where it was → keyboard W/S continues from here
      S.thrMode = 'HOLD';
      S.autoHold = true;
      S.pickup = false;
    }
    S.fs = 'HOLD';
    S.fsCancel = false;
  }
  note('PAD LOST');
  beep(880, 110, 3);
}

function readPad(now: number) {
  const P = S.pad;
  let nextSrc: 'NONE' | 'OS_RC' | 'WEB_RC' | 'XBOX' = 'NONE';
  let nextId = '';
  let rcAxes: number[] | null = null;
  let xboxGp: Gamepad | null = null;

  // Priority 1: Native Linux OS HID RC reader from bridge.py (unmangled raw EdgeTX channels)
  const osRc = link.up ? link.st?.rc : null;
  if (osRc && Array.isArray(osRc.ch) && osRc.ch.length >= 4) {
    nextSrc = 'OS_RC';
    nextId = `RC · ${cleanName(osRc.name, 'RADIO')}`;
    rcAxes = osRc.ch.slice(0, 8).map(fin);
  } else {
    // Priority 2 & 3: Browser Gamepad API (Windows / preview fallback / Xbox)
    try {
      const pads = Array.from(navigator.getGamepads?.() ?? []).filter((g): g is Gamepad => !!g && g.connected && g.axes.length >= 4);
      const rc = pads.find((g) => g.mapping !== 'standard' || RC_ID_RE.test(g.id));
      if (rc) {
        nextSrc = 'WEB_RC';
        nextId = `RC · ${cleanName(rc.id, 'RADIO')}`;
        if (rc.mapping === 'standard' && rc.buttons.length >= 8) {
          // Undo Chromium evdev remapping of EdgeTX ABS_Z -> buttons[6] and ABS_RZ -> buttons[7]
          rcAxes = [
            fin(rc.axes[0]),
            fin(rc.axes[1]),
            fin(rc.buttons[6].value) * 2 - 1,
            fin(rc.axes[2]),
            fin(rc.axes[3]),
            fin(rc.buttons[7].value) * 2 - 1,
          ];
        } else {
          rcAxes = Array.from(rc.axes.slice(0, 8), fin);
        }
      } else {
        const xb = pads.find((g) => g.mapping === 'standard' && g.buttons.length >= 16 && !RC_ID_RE.test(g.id)) ?? null;
        if (xb) {
          nextSrc = 'XBOX';
          nextId = `XBOX · ${cleanName(xb.id, 'GAMEPAD')}`;
          xboxGp = xb;
        }
      }
    } catch {
      /* gamepad API blocked */
    }
  }

  if (nextSrc === 'NONE') {
    if (P.on) padLost(now);
    return;
  }

  const isRc = nextSrc === 'OS_RC' || nextSrc === 'WEB_RC';
  const fresh = !P.on || P.src !== nextSrc;
  if (fresh) {
    P.on = true;
    P.src = nextSrc;
    P.rc = isRc;
    P.id = nextId;
    P.gain = 0; // authority fades back in over 400 ms — no spike on reconnect
    P.bindTarget = null;
    rcCh5SeenLow = false;
    if (isRc && S.arm !== 'ARMED' && S.thrMode !== 'DIRECT') {
      S.thrMode = 'DIRECT'; // real RC throttle stick defaults to DIRECT
    }
  }
  P.rc = isRc;
  P.src = nextSrc;
  if (isRc && rcAxes) {
    P.axes = rcAxes;
    if (P.bindTarget !== null && S.arm !== 'ARMED') {
      for (let i = 0; i < rcAxes.length; i++) {
        if (Math.abs((rcAxes[i] ?? 0) - (bindBase[i] ?? 0)) > 0.35) {
          const role = P.bindTarget;
          P.bindTarget = null;
          setRcBind(role, { ch: i });
          note(`BOUND ${role.toUpperCase()} -> CH${i + 1}`);
          beep(990, 60);
          break;
        }
      }
    }
    const axisVal = (b: RcAxisBind) => (rcAxes![b.ch] ?? 0) * (b.inv ? -1 : 1);
    const roll = axisVal(cfg.rcMap.roll);
    const pitch = axisVal(cfg.rcMap.pitch);
    const thrRaw = axisVal(cfg.rcMap.thr);
    const yaw = axisVal(cfg.rcMap.yaw);
    P.rx = roll;
    P.ry = -pitch; // EdgeTX pitch forward is +1; engine.ts negates P.ry
    P.lx = yaw;
    P.ly = -thrRaw; // visual left-stick scope only
    P.rt = clamp(((thrRaw + 1) * 0.5 - 0.02) / 0.98, 0, 1); // 2% bottom deadzone -> stick down = exact 0
    P.lt = 0; // never let RC throttle trigger Xbox Precision!
    P.bits = 0; // never map raw RC buttons to Xbox KILL/TAKEOFF
    if (fresh) P.prev = 0;
  } else if (xboxGp) {
    let b = 0;
    for (let i = 0; i < 16; i++) if (xboxGp.buttons[i].pressed) b |= 1 << i;
    if (fresh) P.prev = b & ~2; // swallow phantom button edges, but never a held KILL
    P.axes = Array.from(xboxGp.axes.slice(0, 4), fin);
    P.lx = fin(xboxGp.axes[0]);
    P.ly = fin(xboxGp.axes[1]);
    P.rx = fin(xboxGp.axes[2]);
    P.ry = fin(xboxGp.axes[3]);
    P.lt = fin(xboxGp.buttons[6].value);
    P.rt = fin(xboxGp.buttons[7].value);
    P.bits = b;
  }
  if (fresh) {
    if (P.lost) {
      P.lost = false;
      if (S.fs !== 'OK') S.fs = 'OK';
      note(isRc ? 'RC BACK' : 'PAD BACK');
      beep(990, 60, 2);
    } else bump();
  }
}

function dz1(v: number): number {
  const a = Math.abs(v);
  if (a <= cfg.dz) return 0;
  return Math.sign(v) * Math.min(1, (a - cfg.dz) / (1 - cfg.dz));
}

function stick(x: number, y: number): [number, number] {
  const m = Math.hypot(x, y);
  if (m <= cfg.dz) return [0, 0];
  const k = Math.min(1, (m - cfg.dz) / (1 - cfg.dz)) / m;
  return [x * k, y * k];
}
const expo = (v: number) => (1 - cfg.expo) * v + cfg.expo * v * v * v;
const trig = (v: number) => clamp((v - 0.05) / 0.9, 0, 1);

// ───────────────────────── keyboard (true key state; OS/driver keyup+keydown repeat never reaches the engine)
const keys = new Set<string>();
const KEY_UP_GRACE_MS = 95; // bridges hardware/driver keyup+keydown repeat bursts (~30-60 ms)
const keyUpAt = new Map<string, number>();
const kb = { roll: 0, pitch: 0, yaw: 0, thr: 0 };
const axis = (p: string, n: string) => (keys.has(p) ? 1 : 0) - (keys.has(n) ? 1 : 0);
const ramp = (v: number, t: number, dt: number) => toward(v, t, (t === 0 ? 6 : 4) * dt);
const FLIGHT = ['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'];
const OWNED = new Set([...FLIGHT, 'Space', 'Enter', 'Escape', 'ShiftLeft', 'ShiftRight', 'KeyR', 'KeyT', 'KeyL', 'KeyM', 'KeyH', 'Digit1', 'Digit2', 'BracketLeft', 'BracketRight']);
const typing = (e: KeyboardEvent) => {
  const t = e.target as HTMLInputElement | HTMLSelectElement | null;
  if (!t) return false;
  if (t.tagName === 'SELECT') return true;
  return t.tagName === 'INPUT' && (t.type === 'text' || t.type === 'number');
};

function onKeyDown(e: KeyboardEvent) {
  if (e.code === 'Space' || e.code === 'Escape') {
    e.preventDefault(); // KILL works everywhere, even inside a text field
    if (!e.repeat) kill(e.code === 'Space' ? 'SPACE' : 'ESC');
    return;
  }
  if (typing(e) || e.ctrlKey || e.altKey || e.metaKey) return; // never fly on browser shortcuts
  if (OWNED.has(e.code)) e.preventDefault();
  const wasHeld = keys.has(e.code);
  keyUpAt.delete(e.code);
  if (e.repeat || wasHeld) return; // OS/driver repeat spam dropped; key remains held
  keys.add(e.code);
  switch (e.code) {
    case 'KeyT': cmd('TAKEOFF'); break;
    case 'KeyL': cmd('LAND'); break;
    case 'Digit1': cmd('STAB'); break;
    case 'Digit2': cmd('ALT'); break;
    case 'KeyM': setThrMode(S.thrMode === 'HOLD' ? 'DIRECT' : 'HOLD'); break;
    case 'BracketLeft': setCfg({ cap: cfg.cap - 0.05 }); break;
    case 'BracketRight': setCfg({ cap: cfg.cap + 0.05 }); break;
    case 'KeyH': S.legend = !S.legend; bump(); break;
  }
}
function onKeyUp(e: KeyboardEvent) {
  if (keys.has(e.code)) keyUpAt.set(e.code, performance.now());
  if (OWNED.has(e.code) && !typing(e)) e.preventDefault();
}
function releaseAll(focus: boolean) {
  keys.clear(); // key-ups are lost while unfocused → assume everything released
  keyUpAt.clear();
  S.uiArm = false;
  S.focus = focus;
  S.hidden = document.hidden;
  bump();
}

// ───────────────────────── 100 Hz tick
let last = performance.now();
let acc = 0;

function tick(now: number) {
  const dt = clamp((now - last) / 1000, 0, 0.05);
  last = now;
  for (const [code, tUp] of keyUpAt) {
    if (now - tUp >= KEY_UP_GRACE_MS) {
      keys.delete(code);
      keyUpAt.delete(code);
    }
  }
  readPad(now);
  const P = S.pad, R = S.raw, o = S.out;

  // 1 · KILL first, level-triggered (standard gamepad only; raw RC buttons never trigger KILL)
  if (P.on && !P.rc && P.bits & 2 && !(P.prev & 2 && S.arm === 'KILLED')) kill('B');

  // 2 · bridge supervision: its kill latch always wins; a restarted bridge never inherits ARMED
  const st = link.up ? link.st : null;
  if (link.up && now - link.rxAt > 700) link.drop();
  if (st) {
    S.tx.bytes = link.bytes ?? S.tx.bytes;
    S.tx.seq = st.seq;
    S.tx.mode = st.mode;
    S.tx.hz = st.hz;
    if (st.host !== S.target.host || st.port !== S.target.port) {
      S.target = { host: st.host, port: st.port };
      bump();
    }
    if (S.arm === 'ARMED' && now - armedAt > 500 && (st.killed || st.sid !== armSid)) kill('BRIDGE');
  }

  // 3 · shaping
  P.gain = P.on ? Math.min(1, P.gain + dt / 0.4) : 0;
  const [rx, ry] = stick(P.rx, P.ry);
  const [lx, ly] = P.rc ? [dz1(P.lx), 0] : stick(P.lx, P.ly);
  const shift = keys.has('ShiftLeft') || keys.has('ShiftRight');
  const fine = (R.fine = Math.max(P.rc ? 0 : trig(P.lt) * P.gain, shift ? 1 : 0)); // LT / Shift = precision
  const rate = 1 - 0.6 * fine;
  kb.roll = ramp(kb.roll, axis('ArrowRight', 'ArrowLeft') * cfg.kb, dt);
  kb.pitch = ramp(kb.pitch, axis('ArrowUp', 'ArrowDown') * cfg.kb, dt);
  kb.yaw = ramp(kb.yaw, axis('KeyD', 'KeyA') * cfg.kb, dt);
  kb.thr = keys.has('KeyW') && S.thrMode === 'DIRECT' ? Math.min(1, kb.thr + (shift ? 0.2 : 0.5) * dt) : Math.max(0, kb.thr - 2.5 * dt);
  R.roll = clamp(expo(rx) * P.gain + kb.roll, -1, 1) * rate;
  R.pitch = clamp(expo(-ry) * P.gain + kb.pitch, -1, 1) * rate;
  R.yaw = clamp(expo(lx) * P.gain + kb.yaw, -1, 1) * rate;
  R.climb = P.rc ? clamp(axis('KeyW', 'KeyS'), -1, 1) : clamp(expo(-ly) * P.gain + axis('KeyW', 'KeyS'), -1, 1);
  if (P.rc) {
    R.thr = Math.max(P.rt * P.gain, kb.thr); // linear RC throttle stick
  } else {
    const rt = trig(P.rt);
    R.thr = Math.max((0.7 * rt + 0.3 * rt * rt) * P.gain, kb.thr);
  }
  const kbA = FLIGHT.some((k) => keys.has(k));
  if (kbA !== S.kbActive) {
    S.kbActive = kbA;
    bump();
  }

  // 4 · throttle model
  const armed = S.arm === 'ARMED';
  const cap = cfg.cap;
  let zt = 0;
  if (!armed) {
    S.hold = 0;
    S.pickup = false;
    S.fs = 'OK';
  } else if (S.thrMode === 'HOLD') {
    if (R.climb !== 0) S.fsCancel = true; // any pilot throttle input cancels the auto-descent
    if (S.fs === 'HOLD' && cfg.descent && !S.fsCancel && now - P.lostAt > cfg.grace * 1000) {
      S.fs = 'DESCEND';
      note('AUTO DESCENT');
    }
    if (S.fs === 'DESCEND') {
      if (S.fsCancel) S.fs = 'HOLD';
      else S.hold = Math.max(0, S.hold - 0.1 * dt);
    }
    if (st && st.fs !== 'OK' && link.bytes) S.hold = Math.min(S.hold, new DataView(link.bytes.buffer).getFloat32(18, true)); // resume bumplessly after a bridge-side failsafe
    S.hold = clamp(S.hold + R.climb * 0.25 * rate * dt, 0, cap);
    zt = S.hold;
  } else {
    const d = R.thr * cap; // full trigger = cap → full resolution over the usable range
    if (S.pickup && (Math.abs(d - S.hold) < 0.05 || (S.hold < 0.02 && d < 0.05))) {
      S.pickup = false;
      bump();
    }
    zt = S.pickup ? S.hold : d;
  }

  // 5 · wire values: slew-limited (bounds any glitch), finite, capped, interlocked
  o.x = toward(o.x, fin(R.roll) * (cfg.invR ? -1 : 1), 8 * dt);
  o.y = toward(o.y, fin(R.pitch) * (cfg.invP ? -1 : 1), 8 * dt);
  o.yaw = toward(o.yaw, fin(R.yaw) * (cfg.invY ? -1 : 1), 8 * dt);
  const zc = armed && now - armedAt > 150 ? clamp(fin(zt), 0, cap) : 0; // DISARMED INTERLOCK: z = 0, always (and while ARM packets are on the wire)
  o.z = zc > o.z ? Math.min(zc, o.z + 2.5 * dt) : zc;

  // 6 · arm gesture: hold LB+RB / Shift+Enter / on-screen, with preconditions
  const thr0 = R.thr < 0.02 && !keys.has('KeyW');
  const ctr = Math.abs(R.roll) < 0.1 && Math.abs(R.pitch) < 0.1 && Math.abs(R.yaw) < 0.1 && Math.abs(R.climb) < 0.1;
  if (thr0 !== S.chk.thr || ctr !== S.chk.ctr) {
    S.chk.thr = thr0;
    S.chk.ctr = ctr;
    bump();
  }
  const chord = (P.on && (P.bits & 48) === 48) || keys.has('KeyR') || S.uiArm;
  const linkOk = !link.up || !!st;
  const can = S.arm === 'ARMED' ? thr0 && o.z < 0.02 : S.arm === 'SAFE' ? thr0 && ctr && linkOk : thr0;
  if (chord && !armLatch) {
    if (can) {
      S.armProg += dt / 0.8;
      if (S.armProg >= 1) {
        armLatch = true; // one action per deliberate hold
        S.armProg = 0;
        armAction(now);
      }
    } else {
      S.armProg = 0;
      S.armDeny = now;
    }
  } else {
    S.armProg = 0;
    if (!chord) armLatch = false;
  }

  // 6b · optional RC radio ARM switch (opt-in, uses mapped arm channel, low->high edge + thr 0 + centred)
  if (P.on && P.rc && cfg.rcArm && P.axes.length > cfg.rcMap.arm.ch) {
    const armVal = (P.axes[cfg.rcMap.arm.ch] ?? -1) * (cfg.rcMap.arm.inv ? -1 : 1);
    if (armVal < -0.2) rcCh5SeenLow = true;
    if (S.arm === 'ARMED' && armVal < 0.0) {
      armAction(now);
    } else if (S.arm === 'SAFE' && rcCh5SeenLow && armVal > 0.5) {
      if (thr0 && ctr && linkOk) {
        armAction(now);
      } else {
        S.armDeny = now;
        rcCh5SeenLow = false; // must flip switch back down before retrying
      }
    }
  }

  // 7 · discrete pad commands (edge-triggered, standard gamepad only)
  if (P.on && !P.rc) {
    const e = P.bits & ~P.prev;
    P.prev = P.bits;
    if (e & 1) cmd('TAKEOFF');
    if (e & 4) cmd('LAND');
    if (e & 8) cmd('FLT');
    if (e & 4096) setCfg({ cap: cfg.cap + 0.05 });
    if (e & 8192) setCfg({ cap: cfg.cap - 0.05 });
    if (e & 16384) setThrMode('DIRECT');
    if (e & 32768) setThrMode('HOLD');
  }

  // 8 · transmit. Hidden tab → stop feeding the bridge so its own failsafe takes over with correct timing.
  if (st && !document.hidden) link.send({ t: 'ctl', x: r4(o.x), y: r4(o.y), z: r4(o.z), yaw: r4(o.yaw), armed: S.arm === 'ARMED' });
  acc += dt;
  while (acc >= 0.02) {
    acc -= 0.02;
    const r = pk.next(o.x, o.y, o.z, o.yaw);
    if (!link.up) {
      S.tx.bytes = r.bytes;
      S.tx.seq = r.seq;
      S.tx.mode = r.mode;
      S.tx.hz = 50;
    }
  }
}

let started = false;
export function start() {
  if (started) return;
  started = true;
  window.addEventListener('keydown', onKeyDown, true);
  window.addEventListener('keyup', onKeyUp, true);
  window.addEventListener('blur', () => releaseAll(false));
  window.addEventListener('focus', () => releaseAll(true));
  document.addEventListener('visibilitychange', () => releaseAll(!document.hidden && document.hasFocus()));
  window.addEventListener('pointerup', () => {
    const a = document.activeElement as HTMLElement | null;
    if (a && a.tagName === 'BUTTON') a.blur(); // Space/Enter must never "click" a focused button
  });
  window.addEventListener('gamepadconnected', () => readPad(performance.now()));
  window.addEventListener('gamepaddisconnected', () => readPad(performance.now()));
  link.hello = () => ({ cap: cfg.cap });
  link.onChange = () => {
    if (!link.up) beep(880, 110, 3);
    note(link.up ? 'BRIDGE UP' : 'BRIDGE LOST');
  };
  link.connect();
  setInterval(() => tick(performance.now()), 10);
}

// ───────────────────────── live FC PID parameters (UDP "TUNE" packet via bridge)
export interface PidParams {
  kp_angle: number;
  rp_kp: number;
  rp_ki: number;
  rp_kd: number;
  rp_d_cutoff_hz: number;
  yaw_kp: number;
  yaw_ki: number;
  max_angle_deg: number;
  max_throttle: number;
  idle_spin: number;
}

export const DEFAULT_PID: PidParams = {
  kp_angle: 4.5,
  rp_kp: 0.001,
  rp_ki: 0.0006,
  rp_kd: 0.000045,
  rp_d_cutoff_hz: 20,
  yaw_kp: 0.003,
  yaw_ki: 0.0015,
  max_angle_deg: 25,
  max_throttle: 0.72,
  idle_spin: 0.05,
};

export const RIG_PID: PidParams = {
  kp_angle: 4.5,
  rp_kp: 0.0008,
  rp_ki: 0.0,
  rp_kd: 0.00003,
  rp_d_cutoff_hz: 20,
  yaw_kp: 0.003,
  yaw_ki: 0.0,
  max_angle_deg: 20,
  max_throttle: 0.6,
  idle_spin: 0.05,
};

const PID_KEY = 'gs_pid_v1';

export function loadPid(): PidParams {
  try {
    const raw = localStorage.getItem(PID_KEY);
    if (!raw) return { ...DEFAULT_PID };
    return { ...DEFAULT_PID, ...JSON.parse(raw) };
  } catch {
    return { ...DEFAULT_PID };
  }
}

export function savePid(p: PidParams) {
  try {
    localStorage.setItem(PID_KEY, JSON.stringify(p));
  } catch {
    /* ignore */
  }
}

export function sendPid(p: PidParams) {
  savePid(p);
  link.send({ t: 'pid', ...p });
  note('PID SENT -> FC');
}
````


### `groundstation/web/src/ui/Overlays.tsx`

````tsx
import { useRef, useState } from 'react';
import { S, bump, cfg, DEFAULT_PID, RC_PRESETS, RIG_PID, loadPid, savePid, sendPid, setCfg, setRcBind, setRcMap, setTarget, startRcBind, type Cfg, type PidParams, type RcRole } from '../core/engine';
import { link } from '../core/link';
import { useFrame, useSnap, useTicker } from './hooks';

/** Connection alerts — full-viewport pulsing frame + banner. Impossible to miss, never blocks KILL. */
export function Alerts() {
  useSnap();
  const sub = useRef<HTMLDivElement>(null);
  const armed = S.arm === 'ARMED';
  const linkLost = link.everUp && !link.up;
  const padLost = S.pad.lost;

  useFrame((t) => {
    if (!sub.current || !S.pad.lost || linkLost) return;
    let s = 'KEYBOARD LIVE · PAD RECONNECTS AUTOMATICALLY';
    if (S.arm === 'ARMED') {
      const left = cfg.grace - (t - S.pad.lostAt) / 1000;
      if (S.fs === 'DESCEND') s = 'AUTO DESCENT −10 %/s · W/S TAKES OVER';
      else if (S.fsCancel) s = 'KEYBOARD HAS THROTTLE';
      else if (S.thrMode === 'HOLD' && cfg.descent && left > 0) s = `THROTTLE HELD · DESCENT IN ${left.toFixed(1)} s · W/S TAKES OVER`;
      else s = 'THROTTLE HELD · KEYBOARD LIVE';
    }
    if (sub.current.textContent !== s) sub.current.textContent = s;
  });

  const a = link.superseded
    ? { title: 'TAB REPLACED', sub: 'ANOTHER GROUNDSTATION TAB IS ACTIVE · CLOSE THIS TAB', hot: false }
    : linkLost
      ? { title: 'BRIDGE LOST', sub: 'UPLINK ON BRIDGE FAILSAFE · RESTART start.bat', hot: true }
      : padLost
        ? { title: 'CONTROLLER LOST', sub: '', hot: armed }
        : !S.focus
          ? { title: 'WINDOW UNFOCUSED', sub: 'KEYBOARD OFF · CLICK TO RESUME', hot: false }
          : null;
  if (!a) return null;
  const c = a.hot ? 'var(--color-kill)' : 'var(--color-warn)';

  return (
    <>
      <div className="alarm pointer-events-none fixed inset-0 z-40" style={{ ['--alarm' as string]: c }} />
      <div role="alert" className="drop pointer-events-none fixed left-1/2 top-16 z-40 w-max max-w-[92vw] -translate-x-1/2 text-center" style={{ background: c, color: '#08090a' }}>
        <div className="flex items-stretch">
          <span className="w-3 shrink-0" style={{ background: 'repeating-linear-gradient(135deg,#08090a 0 6px,transparent 6px 12px)' }} />
          <div className="px-6 py-2.5">
            <div className="text-2xl font-semibold tracking-[0.24em]">{a.title}</div>
            <div ref={sub} className="mt-1 text-[11px] tracking-[0.16em]">
              {a.sub}
            </div>
          </div>
          <span className="w-3 shrink-0" style={{ background: 'repeating-linear-gradient(135deg,#08090a 0 6px,transparent 6px 12px)' }} />
        </div>
      </div>
    </>
  );
}

const MAP: [string, string[], string[]][] = [
  ['ROLL · PITCH', ['R-STICK'], ['←', '→', '↑', '↓']],
  ['YAW', ['L-STICK ↔'], ['A', 'D']],
  ['THROTTLE · DIRECT', ['RT'], ['W']],
  ['CLIMB · HOLD', ['L-STICK ↕'], ['W', 'S']],
  ['PRECISION', ['LT'], ['SHIFT']],
  ['ARM · DISARM  hold', ['LB', 'RB'], ['R']],
  ['KILL', ['B'], ['SPACE', 'ESC']],
  ['TAKEOFF', ['A'], ['T']],
  ['LAND', ['X'], ['L']],
  ['STAB ⇄ ALT HOLD', ['Y'], ['1', '2']],
  ['DIRECT ⇄ HOLD', ['D-PAD ◄ ►'], ['M']],
  ['CAP ± 5', ['D-PAD ▲ ▼'], ['[', ']']],
];

export function Legend() {
  useSnap();
  if (!S.legend) return null;
  const close = () => {
    S.legend = false;
    bump();
  };
  return (
    <div className="fixed inset-0 z-30 grid place-items-center bg-bg/80 p-4 backdrop-blur-sm" onClick={close}>
      <div className="drop w-full max-w-xl border border-line bg-panel">
        <div className="grid grid-cols-[1.3fr_1fr_1fr] gap-px bg-line">
          {['CONTROL MAP', 'XBOX', 'KEYBOARD'].map((h) => (
            <div key={h} className="lbl bg-panel px-3 py-2.5 !text-fg">
              {h}
            </div>
          ))}
          {MAP.map(([fn, pad, key]) => (
            <div key={fn} className="contents">
              <div className={`bg-panel px-3 py-2 text-[12px] tracking-[0.12em] ${fn === 'KILL' ? 'text-kill' : ''}`}>{fn}</div>
              <div className="flex flex-wrap items-center gap-1 bg-panel px-3 py-1.5">
                {pad.map((k) => (
                  <span key={k} className="key">
                    {k}
                  </span>
                ))}
              </div>
              <div className="flex flex-wrap items-center gap-1 bg-panel px-3 py-1.5">
                {key.map((k) => (
                  <span key={k} className="key">
                    {k}
                  </span>
                ))}
              </div>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}

function Slide({ label, k, min, max, step, fmt }: { label: string; k: 'cap' | 'dz' | 'expo' | 'kb' | 'grace'; min: number; max: number; step: number; fmt: (v: number) => string }) {
  return (
    <label className="grid grid-cols-[92px_1fr_44px] items-center gap-3">
      <span className="lbl">{label}</span>
      <input type="range" tabIndex={-1} min={min} max={max} step={step} value={cfg[k]} onChange={(e) => setCfg({ [k]: +e.target.value } as Partial<Cfg>)} />
      <span className="num text-right text-[12px]">{fmt(cfg[k])}</span>
    </label>
  );
}

function Flag({ label, k }: { label: string; k: 'descent' | 'invR' | 'invP' | 'invY' | 'sound' }) {
  return (
    <button className={`cursor-pointer border px-2 py-1.5 text-[11px] tracking-[0.14em] ${cfg[k] ? 'border-fg bg-fg text-bg' : 'border-line text-mute hover:text-fg'}`} onClick={() => setCfg({ [k]: !cfg[k] } as Partial<Cfg>)}>
      {label}
    </button>
  );
}

export function Settings({ open }: { open: boolean }) {
  useSnap();
  useTicker(100);
  const [addr, setAddr] = useState('');
  const [pid, setPid] = useState<PidParams>(() => loadPid());
  if (!open) return null;
  const apply = () => {
    const [h, p] = addr.trim().split(':');
    const port = p ? parseInt(p, 10) : 14550;
    if (/^\d{1,3}(\.\d{1,3}){3}$/.test(h) && port > 0 && port < 65536) {
      setTarget(h, port);
      setAddr('');
    }
  };
  const updPid = (k: keyof PidParams, v: string) => {
    const num = parseFloat(v);
    if (!Number.isFinite(num)) return;
    const next = { ...pid, [k]: num };
    setPid(next);
    savePid(next);
  };
  const applyPreset = (preset: PidParams) => {
    const next = { ...preset };
    setPid(next);
    savePid(next);
  };
  const pc = (v: number) => `${Math.round(v * 100)}%`;
  const pidSeq = link.up ? link.st?.pid_seq ?? 0 : 0;
  const fields: { k: keyof PidParams; label: string; step: string }[] = [
    { k: 'kp_angle', label: 'ANGLE Kp', step: '0.1' },
    { k: 'max_angle_deg', label: 'MAX ANG °', step: '1' },
    { k: 'rp_kp', label: 'RP Kp', step: '0.0001' },
    { k: 'rp_ki', label: 'RP Ki', step: '0.0001' },
    { k: 'rp_kd', label: 'RP Kd', step: '0.000005' },
    { k: 'rp_d_cutoff_hz', label: 'D LPF Hz', step: '1' },
    { k: 'yaw_kp', label: 'YAW Kp', step: '0.0005' },
    { k: 'yaw_ki', label: 'YAW Ki', step: '0.0005' },
    { k: 'max_throttle', label: 'THR CAP', step: '0.02' },
    { k: 'idle_spin', label: 'IDLE SPIN', step: '0.01' },
  ];
  return (
    <div className="drop fixed right-0 top-[45px] z-30 max-h-[calc(100vh-56px)] w-[380px] max-w-full space-y-3 overflow-y-auto border border-line bg-panel p-4 shadow-2xl">
      <Slide label="THROTTLE CAP" k="cap" min={0.1} max={1} step={0.05} fmt={pc} />
      <Slide label="DEADZONE" k="dz" min={0.02} max={0.25} step={0.01} fmt={pc} />
      <Slide label="EXPO" k="expo" min={0} max={0.8} step={0.05} fmt={pc} />
      <Slide label="KEY THROW" k="kb" min={0.2} max={1} step={0.05} fmt={pc} />
      <Slide label="LOSS GRACE" k="grace" min={0.5} max={10} step={0.5} fmt={(v) => `${v.toFixed(1)}s`} />
      <div className="flex flex-wrap gap-1.5 border-t border-line pt-3">
        <Flag label="AUTO DESCENT" k="descent" />
        <Flag label="SOUND" k="sound" />
        <Flag label="INV ROLL" k="invR" />
        <Flag label="INV PITCH" k="invP" />
        <Flag label="INV YAW" k="invY" />
      </div>
      {S.pad.rc && (
        <div className="space-y-2 border-t border-line pt-3">
          <div className="flex items-center justify-between gap-2">
            <span className="lbl !text-fg">RC RADIO</span>
            <span className={`px-1.5 py-0.5 text-[9px] font-semibold tracking-[0.12em] ${S.pad.src === 'OS_RC' ? 'bg-ok text-bg' : 'border border-warn text-warn'}`}>
              {S.pad.src === 'OS_RC' ? 'OS HID · DIRECT' : 'WEB GAMEPAD'}
            </span>
          </div>
          <div className="flex items-center gap-1.5">
            <button
              className="cursor-pointer border border-line px-2 py-1 text-[10px] tracking-[0.1em] text-mute hover:border-fg hover:text-fg"
              onClick={() => setRcMap(RC_PRESETS.AETR)}
            >
              POCKET AETR
            </button>
            <button
              className="cursor-pointer border border-line px-2 py-1 text-[10px] tracking-[0.1em] text-mute hover:border-fg hover:text-fg"
              onClick={() => setRcMap(RC_PRESETS.TAER)}
            >
              TAER
            </button>
            <button
              className={`ml-auto cursor-pointer border px-2 py-1 text-[10px] tracking-[0.1em] ${
                cfg.rcArm ? 'border-warn bg-warn text-bg' : 'border-line text-mute hover:text-fg'
              }`}
              onClick={() => setCfg({ rcArm: !cfg.rcArm })}
            >
              ARM SW: {cfg.rcArm ? 'ON' : 'OFF'}
            </button>
          </div>
          <div className="space-y-1">
            {([
              ['roll', 'ROLL'],
              ['pitch', 'PITCH'],
              ['thr', 'THROTTLE'],
              ['yaw', 'YAW'],
              ['arm', 'ARM SW'],
            ] as [RcRole, string][]).map(([role, label]) => {
              const bind = cfg.rcMap[role];
              const rawVal = (S.pad.axes[bind.ch] ?? 0) * (bind.inv ? -1 : 1);
              const pct = Math.max(0, Math.min(100, (rawVal + 1) * 50));
              const binding = S.pad.bindTarget === role;
              return (
                <div key={role} className="grid grid-cols-[62px_54px_1fr_34px_54px] items-center gap-1 text-[10px]">
                  <span className="lbl !text-[9px]">{label}</span>
                  <select
                    value={bind.ch}
                    onChange={(e) => setRcBind(role, { ch: Number(e.target.value) })}
                    className="num border border-line bg-bg px-1 py-0.5 text-[10px] outline-none focus:border-fg"
                  >
                    {[0, 1, 2, 3, 4, 5, 6, 7].map((ch) => (
                      <option key={ch} value={ch}>{`CH${ch + 1}`}</option>
                    ))}
                  </select>
                  <button
                    disabled={S.arm === 'ARMED'}
                    onClick={() => startRcBind(binding ? null : role)}
                    className={`cursor-pointer border px-1.5 py-0.5 text-[9px] tracking-[0.08em] ${
                      binding ? 'blink border-warn bg-warn text-bg' : 'border-line text-mute hover:border-fg hover:text-fg'
                    }`}
                  >
                    {binding ? 'MOVE...' : 'BIND'}
                  </button>
                  <button
                    onClick={() => setRcBind(role, { inv: !bind.inv })}
                    className={`cursor-pointer border px-1 py-0.5 text-[9px] ${
                      bind.inv ? 'border-fg bg-fg text-bg' : 'border-line text-mute hover:text-fg'
                    }`}
                  >
                    INV
                  </button>
                  <div className="relative h-4 border border-line bg-bg">
                    <div className="absolute inset-y-0 left-0 bg-ok/40" style={{ width: `${pct.toFixed(0)}%` }} />
                    <span className="num relative block text-center text-[9px] leading-4">{rawVal.toFixed(2)}</span>
                  </div>
                </div>
              );
            })}
          </div>
          <div className="grid grid-cols-4 gap-1 pt-1 text-[9px]">
            {[0, 1, 2, 3, 4, 5, 6, 7].map((i) => (
              <div key={i} className="flex justify-between border border-line bg-bg px-1 py-0.5">
                <span className="text-mute">{`C${i + 1}`}</span>
                <span className="num">{(S.pad.axes[i] ?? 0).toFixed(2)}</span>
              </div>
            ))}
          </div>
        </div>
      )}
      <div className="space-y-2 border-t border-line pt-3">
        <div className="flex items-center justify-between">
          <span className="lbl !text-fg">FC PID PARAMETERS (LIVE UDP)</span>
          <span className="num text-[10px] text-mute">{link.up ? `SEQ ${pidSeq}` : 'OFFLINE'}</span>
        </div>
        <div className="grid grid-cols-2 gap-x-2.5 gap-y-2">
          {fields.map((f) => (
            <label key={f.k} className="flex flex-col gap-0.5">
              <span className="lbl !text-[9px]">{f.label}</span>
              <input
                type="number"
                step={f.step}
                value={pid[f.k]}
                onChange={(e) => updPid(f.k, e.target.value)}
                className="num w-full border border-line bg-bg px-2 py-1 text-[12px] outline-none focus:border-fg"
              />
            </label>
          ))}
        </div>
        <div className="flex gap-1.5 pt-1">
          <button
            className="cursor-pointer border border-line px-2.5 py-1.5 text-[10px] tracking-[0.12em] text-mute hover:border-fg hover:text-fg"
            onClick={() => applyPreset(RIG_PID)}
          >
            RIG (Ki=0)
          </button>
          <button
            className="cursor-pointer border border-line px-2.5 py-1.5 text-[10px] tracking-[0.12em] text-mute hover:border-fg hover:text-fg"
            onClick={() => applyPreset(DEFAULT_PID)}
          >
            DEFAULT
          </button>
          <button
            className={`ml-auto px-3 py-1.5 text-[11px] font-semibold tracking-[0.14em] ${
              link.up ? 'cursor-pointer border border-ok bg-ok text-bg hover:brightness-110' : 'cursor-not-allowed border border-line text-mute'
            }`}
            disabled={!link.up}
            onClick={() => sendPid(pid)}
          >
            SEND → FC
          </button>
        </div>
      </div>
      <div className="flex gap-1.5 border-t border-line pt-3">
        <input
          type="text"
          value={addr}
          onChange={(e) => setAddr(e.target.value)}
          onKeyDown={(e) => e.key === 'Enter' && apply()}
          placeholder="custom target  ip:port"
          spellCheck={false}
          className="num min-w-0 flex-1 border border-line bg-bg px-2 py-1.5 text-[12px] outline-none placeholder:text-mute focus:border-fg"
        />
        <button className="cursor-pointer border border-line px-3 text-[11px] tracking-[0.14em] hover:border-fg" onClick={apply}>
          SET
        </button>
      </div>
    </div>
  );
}
````


### `docs/PROTOCOL.md`

````markdown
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
````


### `docs/HARDWARE_V3.md`

````markdown
# Hardware Specification — TOP/GND Flight Controller V3

Verified against the manufactured V3 KiCad schematic (`Core.kicad_sch`, `Peripherals.kicad_sch`) and PCB layout (`Drone_Flight_Controller.kicad_pcb`) under [`KiCAD/Drone_Flight_Controller`](../KiCAD/Drone_Flight_Controller).

## 1. MCU & Core Details
- **Module (`U6`)**: `ESP32-S3-MINI-1-N8` (QFN56 rev v0.2, dual-core 240 MHz Xtensa LX7, **8 MB Quad-SPI Flash**, **no PSRAM**, 40 MHz crystal).
- **USB Interface (`USB-C`)**: Direct native USB-D+/D- on `GPIO20` / `GPIO19` (hardware **USB-Serial/JTAG** unit, `VID_303A:PID_1001`). Keep `ARDUINO_USB_MODE=1` (or ESP-IDF USB-Serial/JTAG console enabled) so flashing and hard resets work automatically without pressing `BOOT + RESET` even if firmware crashes.
- **Buttons**:
  - `SW1` (`GPIO0` / `BOOT`): Pulled down via `R8` (`10 kΩ` to `GND`) with `C14` (`100 nF`) debounce cap across the switch.
  - `SW2` (`EN` / `RESET`): Pulled up via `R12` (`10 kΩ` to `+3V3`) with `C11` (`100 nF` to `GND`).

---

## 2. Complete V3 GPIO Pinout

| GPIO | Module Pad | Schematic Net | Function / Connected Hardware |
|---|---|---|---|
| `GPIO0` | 4 | `Net-(U6-GPIO0/BOOT)` | `SW1` Boot button (`10 kΩ` `R8` + `100 nF` `C14`) — keep free |
| `GPIO1` | 5 | `Motor1` | ESC 1 PWM/DShot via `U1` (`74AHC1G125` 5 V buffer, `~OE=GND`) |
| `GPIO2` | 6 | `Motor2` | ESC 2 PWM/DShot via `U3` (`74AHC1G125` 5 V buffer, `~OE=GND`) |
| `GPIO3` | 7 | `Motor3` | ESC 3 PWM/DShot via `U2` (`74AHC1G125` 5 V buffer, `~OE=GND`) |
| `GPIO4` | 8 | `Motor4` | ESC 4 PWM/DShot via `U4` (`74AHC1G125` 5 V buffer, `~OE=GND`) |
| `GPIO5` | 9 | `BATT Monitor` | `ADC1_CH4`: `+BATT` divider `R9=43 kΩ` / `R10=10 kΩ`, RC filter `R11=220 Ω` / `C10=100 nF` |
| `GPIO6` | 10 | `CurrentSense` | `ADC1_CH5`: `U9` (`INA195`, 100 V/V gain, 5 V supply) across external `Shunt` header |
| `GPIO7` | 11 | `IMU ~{RESET}` | `U5` (`BNO055`) pad 11 `~RESET` (active-low) |
| `GPIO8` | 12 | `LED1` | `D13` (`Heartbeat`) via `R19` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO9` | 13 | `LED2` | `D12` (`Armed`) via `R18` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO10` | 14 | `LED3` | `D11` (`Error`) via `R17` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO11` | 15 | `LED4` | `D10` (`GPS Status`) via `R16` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO12` | 16 | `LED5` | `D9` (`Battery Low`) via `R15` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO13` | 17 | `LED6` | `D8` (`Signal`) via `R14` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO14` | 18 | `LED7` | `D19` (`Video`) via `R24` (`1.8 kΩ`) to `GND` — active-high |
| `GPIO17` | 21 | `GPS RX` | `U1TXD` -> External GPS module RX |
| `GPIO18` | 22 | `GPS TX` | `U1RXD` <- External GPS module TX |
| `GPIO19` | 23 | `D-` | USB-C `D-` (native USB-Serial/JTAG) |
| `GPIO20` | 24 | `D+` | USB-C `D+` (native USB-Serial/JTAG) |
| `GPIO21` | 25 | `Buzzer` | Low-side NPN `Q1` (`2N2222A`) driving piezo `BZ1` on `+3V3` |
| `GPIO34` | 29 | `DPS368 ~{CS}` | `U7` (`DPS368` barometer) pad 2 chip select (active-low) |
| `GPIO35` | 31 | `SDI` | Shared `FSPI` MOSI (`DPS368` pad 3 & `J3` SD pad 3; `R27=10 kΩ` pull-up) |
| `GPIO36` | 32 | `SCK` | Shared `FSPI` SCK (`DPS368` pad 4 & `J3` SD pad 5) |
| `GPIO37` | 33 | `SDO` | Shared `FSPI` MISO (`DPS368` pad 5 & `J3` SD pad 7; `R28=10 kΩ` pull-up) |
| `GPIO39` | 35 | `SD_CS` | `J3` (`Micro_SD_Card`) pad 2 chip select (`R26=10 kΩ` pull-up; **see Erratum #1**) |
| `GPIO43` | 39 | `IMU RX` | `U0TXD` -> `U5` (`BNO055`) pad 19 `COM1` (**see Erratum #2**) |
| `GPIO44` | 40 | `IMU TX` | `U0RXD` <- `U5` (`BNO055`) pad 20 `COM0` (**see Erratum #2**) |

> **Note on LEDs:** V3 has **7 discrete SMD status LEDs** on `GPIO8–14`. There are **no** WS2812/NeoPixel RGB LEDs on the PCB.

---

## 3. Sensor & Analog Scaling Details
- **BNO055 IMU (`U5`)**: Configured in **UART mode** (`PS1` pad 5 = `+3V3`, `PS0` pad 6 = `GND`, `COM2`/`COM3` = `GND`, `~BOOT_LOAD_PIN` pad 4 pulled high via `R7 = 10 kΩ`). Default UART parameters: `115200 baud, 8-N-1`. Datasheet: [`BNO055_Datasheet.pdf`](datasheets/BNO055_Datasheet.pdf).
- **DPS368 Barometer (`U7`)**: 4-wire **SPI** on `FSPI` (`SCK=36, MOSI=35, MISO=37, CS=34`). Datasheet: [`DPS368_Datasheet.pdf`](datasheets/DPS368_Datasheet.pdf).
- **GPS (`GPIO17–18`)**: `GY-NEO8M` (`u-blox NEO-8M` with external active ceramic patch antenna, connected via 30 cm 4-pin 2.54 mm jumper cable; `9600 baud` default NMEA, configurable via UBX).
- **Battery Voltage (`GPIO5`, `ADC1_CH4`)**:
  $$V_{\text{BATT}} = V_{\text{ADC}} \cdot \frac{R_9 + R_{10}}{R_{10}} = V_{\text{ADC}} \cdot \frac{43\,\text{k}\Omega + 10\,\text{k}\Omega}{10\,\text{k}\Omega} = 5.3 \cdot V_{\text{ADC}}$$
  At full 4S LiPo (`16.8 V`), `V_ADC ≈ 3.17 V` (safe within `0–3.3 V`, though near the upper end of the ESP32-S3 ADC linear range; always calibrate with a multimeter). Because `GPIO5` and `GPIO6` are on **`ADC1`**, they work concurrently with Wi-Fi.
- **Power Supply**: `+5V` is OR-fed via `BAT60B` Schottky diodes (`D1`, `D2`, `D3`, `D6`, `D7`) and `PTS12066V050` PTC polyfuses (`F1–F5`) from USB-C and all 4 ESC BEC `+5V` pins. `U8` (`TLV75533PDBV`) regulates `+5V` down to `+3V3`.

---

## 4. Airframe, Motors & ESCs

- **Battery**: `CNHL 5000 mAh 4S 40C` LiPo (`14.8 V` nominal, `16.8 V` full; native XT90 adapted to XT60; ~520 g; 200 A continuous discharge rating — always bench-test with props off / smoke stopper and maintain an instant 1-button kill-switch).
- **Motors & Propellers**: 2x CW + 2x CCW `2212 / 920KV` brushless outrunners (`3.5 mm` gold bullet connectors) paired with **`9450` (`9.4 × 5.0"`) self-locking propellers**.
  - **Thermal Limit**: Motor bells specify `3S/PROP 1045`, `4S/PROP 8045`. With `9450` props on 4S, hover is safe (~35% throttle, ~4–6 A/motor around ~1.3 kg AUW), **provided firmware enforces a software max-throttle cap (`~0.70–0.75`)** so full-stick `16.8 V` bursts do not overheat motors or ESCs.
- **ESCs**: Generic `40A 2–4S` Brushless ESCs with integrated `5 V / 3 A` BEC (note: one unit burned out during V1 testing — never stall an armed motor).
  - **Protocol**: Standard **Servo PWM (`1000–2000 µs` pulse width, `50–400 Hz` — no DShot)**.
  - **Calibration & Arming**: Require one-time throttle-range calibration and a stable `1000 µs` idle signal at boot to arm.
  - **Wiring**: All 4 3-pin BEC plugs (`Pad 1 = GND [Brown/Black]`, `Pad 2 = +5V [Red]`, `Pad 3 = PWM [Orange/Yellow]`) can remain fully connected simultaneously thanks to V3's `BAT60B` Schottky OR-ing diodes (`D2, D3, D6, D7`).

---

## 5. Known V3 Hardware Errata

1. **CRITICAL — MicroSD Socket `J3` (`502570-0893`) Pin 6 (`VSS`) wired to `+3V3`:**
   - On the V3 PCB, both `pad 4 (VDD)` and `pad 6 (VSS / Card Ground)` of `J3` are connected to `+3V3` (only the metallic shield `pad 9` is on `GND`).
   - **Impact**: An inserted SD card receives `0 V` across `VDD–VSS`, and its internal ESD protection diodes can clamp the shared `FSPI` lines (`GPIO35/36/37`) whenever they pull `LOW`, corrupting `DPS368` barometer SPI traffic.
   - **Action**: Keep the SD slot **empty** unless `J3` pad 6 has been physically cut from `+3V3` and wire-jumpered to `GND`.
2. **`BNO055` UART shares `GPIO43/44` (`U0TXD/U0RXD`) with ESP32-S3 ROM Bootloader:**
   - Verified on hardware: BNO055 communication recovers reliably after a cold power-cycle (USB unplug/replug), proving physical V3 `GPIO43/44` PCB routing is intact.
   - Datasheet facts ([`BNO055_Datasheet.pdf`](datasheets/BNO055_Datasheet.pdf)): UART error `0xEE 0x07` is **`BUS_OVER_RUN_ERROR`** (p. 103, caused by high-rate UART polling without retry), whereas `SYS_ERR = 0x07` (p. 75) refers to low-power mode availability; `PWR_MODE` (`0x3E`, p. 20) defaults to `0x00` (`Normal Mode`) at POR.
   - **Unverified Hypothesis to Test in Stage 0**: Warm MCU resets/uploads leave `+3V3` continuous while ESP32-S3 ROM `UART0` (`GPIO43`) emits `115200 baud` boot logs directly into `BNO055 RXD`, potentially latching/desynchronizing its UART receiver. In Stage 0, empirically test routing logs exclusively over native USB (`ARDUINO_USB_MODE=1`), pulsing `GPIO7` (`IMU ~RESET`) LOW for `>= 20–50 ms` with TX idle/low after boot followed by `>= 650–850 ms` wait, explicitly writing `PWR_MODE (0x3E) = 0x00`, handling `0xEE 0x07` with pacing + retries, and preferring `IMU` fusion mode (`0x08`, Accel+Gyro) over `NDOF` (`0x0C`) on the airframe.
````
