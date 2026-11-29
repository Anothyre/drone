# BNO055 Diagnostic Handoff

Updated: 2026-10-20

## Current state

- Target board confirmed by user photo: ESP32-S3-MINI-1 on the "TOP/GND Flight Controller V3" PCB.
- Previous diagnostic firmware was uploaded to COM9 and automatically reset the MCU. The current source has since been changed to cap serial output; that bounded-output build still needs uploading.
- Latest bounded-output firmware, including the UART-before-reset experiment, has been uploaded successfully to COM9. One finite snapshot was captured; the monitor should be closed after this investigation turn to release COM9.
- Latest firmware tests both UART assignments: RX44/TX43, then RX43/TX44 if CHIP_ID fails. It also samples GPIO44 idle level 20 times before each UART startup.
- On any failed initialization/read, firmware does not automatically reset the BNO055 or restart the UART. It probes CHIP_ID (0x00), SYS_STATUS (0x39), SYS_ERR (0x3A), OPR_MODE (0x3D), and quaternion register (0x20), once per second.
- Serial output is now capped in source: one complete diagnostic snapshot then a quiet state; successful-operation health logs are capped at ten. This change was made after the last build/upload, so build and upload remain pending.
- Serial output is capped: one complete diagnostic snapshot then a quiet state; successful-operation health logs are capped at ten. Build, upload, and editor diagnostics pass.
- Latest experiment initialized `Serial2` once before pulsing BNO055 reset and kept it open across init attempts, matching the historically responding commit. Build and upload succeeded. It did not restore CHIP_ID communication. No other timing, baud, or sample rate was changed.

## Captured evidence

# BNO055 IMU Investigation Handoff

Updated: 2026-10-20
Audience: AI or engineer responsible for the V3 schematic/PCB and embedded firmware.

## Executive summary

The assembled board is a custom "TOP/GND Flight Controller V3" with an ESP32-S3-MINI-1 and a bare BNO055. Current diagnostic firmware sends the BNO055 UART CHIP_ID request at 115200 baud but receives no valid response. A single finite capture measured ESP GPIO44 HIGH in 20/20 idle samples, tested both UART RX/TX pin assignments, and still received no CHIP_ID response. A controlled firmware change that leaves UART initialized across sensor resets also made no difference.

The immediate failure is below quaternion parsing: the current cold-start path cannot read register `0x00` (CHIP_ID). Changing quaternion rate, sample queue behavior, or fusion settings cannot fix this first failure. The next decisive evidence must establish the actual V3 wiring and whether the UART request reaches the BNO055 and whether a reply leaves it.

This is not a claim that the sensor is defective. The user has multiple identical boards with similar behavior. A prior run did initialize and later received UART error response `EE 07` during quaternion access; that is a distinct historical behavior and must not be confused with the current cold-start silence.

## Hardware identity and source-of-truth warning

The user supplied photos showing the assembled V3 board and the ESP32-S3-MINI-1 module marking. The device uploader independently identified the target as ESP32-S3. The photos are the best available evidence of the assembled board identity.

The KiCad project currently available at `../KiCAD/Drone_Flight_Controller` is not a trustworthy pin map for this photographed board: its MCU symbol and PCB footprint are ESP32-WROOM-32. Its BNO055 routing/reset pin choices differ from current firmware. Treat that project as an older/different revision unless the board designer confirms it is electrically identical to V3.

Facts from that older KiCad revision only (not V3 proof): BNO055 PS0 pad 6 connects to GND; PS1 pad 5 connects to +3.3 V, which matches Bosch UART mode straps (PS0 low, PS1 high); BNO055 reset pad 11 connects to WROOM GPIO2; some communication pins route to WROOM SD pins. Current firmware instead assumes reset GPIO7 and UART GPIO43/44. Do not port old pin assignments to the S3 board without its matching V3 schematic/netlist.

## Current firmware state

Relevant files:

- `src/tasks/imu_task.cpp`: manual BNO055 UART framing, reset, initialization, bounded diagnostic state.
- `include/tasks/imu_task.h`: pin, register, timing, protocol constants.
- `platformio.ini`: PlatformIO environment `esp32-s3-devkitc-1`, Arduino framework, monitor 115200. Bosch BNO055 dependency was removed because task uses direct UART framing and the installed Bosch package documents I2C/SPI interfaces, not this UART path.

Current configured pins/settings:

- `BNO055_TX_PIN = 43`, `BNO055_RX_PIN = 44`, `BNO055_RESET_PIN = 7`.
- UART: 115200 baud, 8-N-1.
- UART protocol constants: start `0xAA`, read command `0x01`, write command `0x00`, read response `0xBB`, write/error response `0xEE`.
- Reset: active-low, 10 ms low; boot wait 800 ms.
- Intended quaternion period: 10 ms (100 Hz). This has not been validated as stable and should only be tuned after basic CHIP_ID comms work.

Current startup order in source: configure GPIO7 high; sample GPIO44 idle state; start Serial2 once; pulse sensor reset; wait 800 ms; try CHIP_ID up to three times. On failure, perform one automatic RX/TX-swapped CHIP_ID test, restore the configured mapping if it fails, read CHIP_ID/SYS_STATUS/SYS_ERR/OPR_MODE/quaternion once, print a completion line, then enter quiet state. There is no repeated diagnostic loop. On successful initialization, health messages are capped at ten.

The current source has been built successfully, uploaded to COM9, and exercised in the one finite snapshot below. The monitor was then closed to release COM9. It is not a proven working flight build; IMU data is unavailable in the current observed run.

## Exact protocol expectation

For a one-byte CHIP_ID read at register `0x00`, the ESP32 should transmit:

`AA 01 00 01`

The BNO055 should respond with:

`BB 01 A0`

`[IMU][TX]` is firmware logging around the UART request. It does not prove the waveform reached the MCU pin, the PCB trace, or the BNO055 RXD pad. Only a logic analyzer/scope at the pins can establish that. Similarly, RX idle HIGH is only an idle-level measurement; it does not prove the RX path is connected or capable of decoding a reply.

## Tests performed and evidence

### Historical run with initial success

User-provided earlier serial log reported:

- `IMU init attempt 1`
- `Initialized IMU successfully.`
- Then `bno_read: error status=0x07` and `Failed to read IMU data.`
- A subsequent reinitialization failed to read the CHIP_ID.

The prior `EE 07` response should be decoded using the datasheet/protocol and exact operation context. Do not assume its meaning based solely on byte value. It happened after initialization and a quaternion read request, unlike the current no-response CHIP_ID failures.

### Cold-start diagnostic captures

Multiple user-provided captures showed three CHIP_ID requests timing out, followed by timeouts on CHIP_ID and other registers. The earliest captured RX buffer contained a stale byte `00`, which the code discarded before requesting CHIP_ID.

On the latest bounded firmware run:

- GPIO44 was sampled as idle HIGH in 20/20 samples before UART startup.
- RX44/TX43: all three CHIP_ID requests `AA 01 00 01` timed out.
- One automatic swap RX43/TX44: CHIP_ID request also timed out; firmware restored RX44/TX43.
- CHIP_ID `0x00`, SYS_STATUS `0x39`, SYS_ERR `0x3A`, OPR_MODE `0x3D`, and quaternion `0x20` length 8 all timed out.
- No valid `BB` response or `EE` status response was logged in this run.
- Firmware printed `[IMU][DIAG] snapshot complete; serial diagnostics now quiet`; no endless output followed.

### Controlled UART lifecycle comparison

The historically responding commit (`734c9ed`) started Serial2 once at TaskIMU entry, then performed the BNO055 hardware reset while UART stayed open. Later direct-UART source had moved `Serial2.end()/begin()` to after each sensor reset. We restored the historical UART-before-reset order, changing no baud, reset delay, or sample rate, then uploaded it.

Result: still no CHIP_ID response on either UART map; all probes timed out. This makes UART end/begin ordering an unlikely explanation for the persistent cold-start silence, though it does not explain the earlier `EE 07` run.

## Findings separated by confidence

Observed directly:

- The USB-connected MCU is detected by esptool as an ESP32-S3.
- User photo identifies the module as ESP32-S3-MINI-1 on the custom V3 board.
- ESP GPIO44 idle level measured HIGH 20/20 times in one diagnostic run.
- Software submitted CHIP_ID read requests at 115200 and waited up to the configured timeout; no valid response bytes were received on either tested pin assignment.
- UART-before-reset lifecycle experiment did not change that result.
- A different historical run initialized and later got `EE 07` on quaternion read.

Not established:

- Whether the logged TX request is electrically present at ESP GPIO43 or BNO055 RXD.
- Whether BNO055 TXD emits any response and whether that response reaches ESP GPIO44.
- Actual V3 net mapping for GPIO43/44/7 versus BNO055 TXD/RXD/RESET.
- BNO055 VDD, VDDIO, reset waveform at the chip, PS0/PS1 voltages, ground continuity, and solder integrity on the assembled V3 board.
- Meaning of status byte `0x07` for the earlier run.
- Whether the earlier minute-long run used the same exact board revision, firmware binary, UART mapping, or reset sequence.

## Requested checks for the board designer/electronics engineer

Please use the V3 schematic/netlist and assembled board, not the older WROOM project, and report actual net names/pad numbers/GPIO numbers.

1. Confirm physical connectivity: ESP GPIO43 to BNO055 RXD, ESP GPIO44 from BNO055 TXD, and ESP GPIO7 to BNO055 active-low RESET. If any differ, state the actual pins and update code mapping accordingly.
2. Confirm BNO055 UART straps at the chip: PS0 low and PS1 high at boot. Also confirm no boot-time strap or reset interference.
3. Confirm VDD and VDDIO voltages at the BNO055 pins during boot and during the failed read, within datasheet limits; confirm common ground and local decoupling.
4. Observe RESET at the BNO055 pad through startup: it should receive the intended active-low pulse and return/stay HIGH. Check whether ESP GPIO7 has another load or board-level pull that changes its level.
5. Capture one startup CHIP_ID exchange with a logic analyzer at ESP TX, sensor RXD, sensor TXD, and ESP RX (or capture two ends in two passes). Decode 115200 8-N-1. Verify whether `AA 01 00 01` arrives at sensor RXD, then whether `BB 01 A0` leaves sensor TXD.
6. If using a multimeter only, it can verify supply, reset static levels, continuity, and strap levels, but not UART data/framing.

Interpret the capture:

- No waveform at ESP GPIO43: firmware UART setup/pin mux/incorrect physical GPIO mapping.
- Waveform at ESP43 but absent at sensor RXD: PCB routing, connector, solder, or net mismatch.
- Correct request at sensor RXD but no response at sensor TXD: sensor not booted, wrong interface straps, reset/power/clock issue, or sensor-side electrical fault.
- Response at sensor TXD but absent at ESP44: route/pin mismatch or signal-integrity issue.
- Valid response at ESP44 but firmware timeout: UART configuration/pin mux/baud/framing/driver behavior.

## Firmware engineer next steps

- Do not keep changing sample rate while CHIP_ID cannot be read. Lower-rate quaternion testing is useful only after a valid CHIP_ID and successful mode setup.
- Keep diagnostics bounded. Current behavior produces one startup diagnostic snapshot then goes quiet; do not restore one-second infinite probing.
- Once basic communication is restored, test CHIP_ID repeatedly at low rate, then OPR_MODE/SYS_STATUS, then quaternion reads at 1-10 Hz before increasing to the intended rate. Keep the first failing request and raw response.
- Decode the historical `EE 07` against the BNO055 UART protocol/datasheet and correlate it with requested register and mode. Treat error response, timeout, invalid header, and bad length as separate failure classes.
- Verify whether direct UART callbacks require particular API state, power-mode setup, or mode-switch delays. The Bosch library package found locally documents I2C/SPI and should not be assumed to provide UART support.
- Preserve successful-read counts and timestamps, but do not enable verbose per-sample logging during reliability runs.

## Work completed in repository

- Replaced the Bosch callback wrapper with direct BNO055 UART read/write framing in `src/tasks/imu_task.cpp` (based on the user-provided prior implementation).
- Added local register/mode/timing constants to `include/tasks/imu_task.h`.
- Removed unused BoschSensortec BNO055 driver dependency from `platformio.ini` after verifying the installed package supports I2C/SPI, while task talks direct UART.
- Added raw response/timeout diagnostics, bounded post-failure register probes, GPIO44 idle sampling, and one-time RX/TX pin swap check.
- Capped diagnostics to one snapshot then quiet; capped successful health logs at ten.
- Restored UART-before-reset lifecycle from historical revision as a controlled experiment; hardware result remained no response.
- PlatformIO build passes for `esp32-s3-devkitc-1`; Pylance/editor diagnostics show no errors in touched C++ files.
- Uploaded and observed finite hardware captures on COM9. Latest monitor was explicitly closed after capture; no serial monitor should be assumed active.

## Safety and workflow notes

- This firmware is diagnostic, not flight-ready: in the observed current condition it receives no IMU data and therefore cannot support a first flight/demo.
- Keep motors physically disarmed during bench tests.
- User asked for autonomous progress and an up-to-date handoff, but explicitly requested efficient work and objected to repeated serial polling. Use one bounded test per concrete hypothesis; do not repeatedly poll or reset without a reason.
- The investigation is not solved. The next highest-value information is matching V3 net mapping or a logic-analyzer capture, not another speculative software patch.
