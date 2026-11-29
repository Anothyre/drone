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
- **Battery Voltage (`GPIO5`, `ADC1_CH4`)**:
  $$V_{\text{BATT}} = V_{\text{ADC}} \cdot \frac{R_9 + R_{10}}{R_{10}} = V_{\text{ADC}} \cdot \frac{43\,\text{k}\Omega + 10\,\text{k}\Omega}{10\,\text{k}\Omega} = 5.3 \cdot V_{\text{ADC}}$$
  At full 4S LiPo (`16.8 V`), `V_ADC ≈ 3.17 V` (safe within `0–3.3 V`, though near the upper end of the ESP32-S3 ADC linear range; always calibrate with a multimeter). Because `GPIO5` and `GPIO6` are on **`ADC1`**, they work concurrently with Wi-Fi.
- **Power Supply**: `+5V` is OR-fed via `BAT60B` Schottky diodes (`D1`, `D2`, `D3`, `D6`, `D7`) and `PTS12066V050` PTC polyfuses (`F1–F5`) from USB-C and all 4 ESC BEC `+5V` pins. `U8` (`TLV75533PDBV`) regulates `+5V` down to `+3V3`.

---

## 4. Known V3 Hardware Errata

1. **CRITICAL — MicroSD Socket `J3` (`502570-0893`) Pin 6 (`VSS`) wired to `+3V3`:**
   - On the V3 PCB, both `pad 4 (VDD)` and `pad 6 (VSS / Card Ground)` of `J3` are connected to `+3V3` (only the metallic shield `pad 9` is on `GND`).
   - **Impact**: An inserted SD card receives `0 V` across `VDD–VSS`, and its internal ESD protection diodes can clamp the shared `FSPI` lines (`GPIO35/36/37`) whenever they pull `LOW`, corrupting `DPS368` barometer SPI traffic.
   - **Action**: Keep the SD slot **empty** unless `J3` pad 6 has been physically cut from `+3V3` and wire-jumpered to `GND`.
2. **`BNO055` UART shares `GPIO43/44` (`U0TXD/U0RXD`) with ESP32-S3 ROM Bootloader:**
   - Every ESP32-S3 reset emits ROM bootloader text at `115200 baud` on `GPIO43` (`U0TXD`) directly into `BNO055 RXD` while the sensor is booting.
   - **Firmware Mitigation**: Route all firmware logging exclusively through native USB (`ARDUINO_USB_MODE=1` / `USB_SERIAL_JTAG`), never initialize `UART0` console logging on `GPIO43/44`, and pulse `GPIO7` (`IMU ~RESET`) **after** MCU boot finishes before opening the IMU UART.
