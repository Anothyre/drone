# TOP/GND Groundstation · V3

Groundstation for the ESP32-S3 quadcopter (`TOP/GND Flight Controller V3`): Xbox / keyboard → 50 Hz binary UDP uplink.

## Run (Windows 11, Python 3.12, no pip installs)

```bat
start.bat mock      :: mock drone + bridge + UI   → test everything without hardware
start.bat           :: real drone 192.168.4.1:14550 (join the drone's Wi-Fi first)
```

The UI opens at `http://127.0.0.1:8765`. First run builds it once (`npm install && npm run build`).
Manual start:

```bat
py -3.12 public\bridge\mock_drone.py
py -3.12 public\bridge\bridge.py --open --local        :: flags: --target ip:port  --cap 0.7  --log  --land-on-loss
```

Opening the UI without the bridge gives **PREVIEW**: everything works, packets are built in the browser and shown, nothing is transmitted.

## Architecture

```
 Browser (React, single offline HTML file)        bridge.py (stdlib only)                    Drone
 ┌────────────────────────────────────┐  WS JSON  ┌──────────────────────────────┐  UDP
 │ pad + keys → engine 100 Hz         │ ────────▶ │ safety gate → 50 Hz thread   │ ──────▶ :14550
 │ HUD 60 fps (direct DOM writes)     │ ◀──────── │ status 20 Hz · CSV logger    │ ◀────── :14551 (future)
 └────────────────────────────────────┘           └──────────────────────────────┘
```

The **bridge owns the 50 Hz clock** (dedicated thread, absolute deadlines, measured jitter < 1 ms). Browsers throttle
timers and stop gamepad polling in hidden tabs, so the UI only feeds setpoints; the heartbeat never depends on it.

| File | Role |
|---|---|
| `public/bridge/bridge.py` | UDP uplink, packing/CRC, event ×5, kill latch, UI-loss failsafe, HTTP+WebSocket server, telemetry socket, CSV log |
| `public/bridge/mock_drone.py` | Validates every packet like the firmware (len, magic, CRC, ranges, seq loss, 500 ms failsafe, interlock) |
| `src/core/protocol.ts` | Same 29-byte packer in TS (byte-identical to the Python reference) |
| `src/core/engine.ts` | Input shaping, throttle models, arm state machine, interlocks, pad-loss handling |
| `src/core/link.ts` | WebSocket link + typed bridge status (incl. telemetry slot) |
| `src/ui/*` | HUD |

## Controls (RC Mode 2 feel)

| Function | Xbox | Keyboard |
|---|---|---|
| Roll / Pitch | Right stick | Arrow keys |
| Yaw | Left stick ↔ | A / D |
| Throttle — **DIRECT** (spring: release = 0) | RT | W (ramps up, falls on release) |
| Climb — **HOLD** (integrator: release = hold) | Left stick ↕ | W / S |
| Precision (rates −60 %) | LT (analog) | Shift |
| **ARM / DISARM** — hold 0.8 s | LB + RB | Shift + Enter |
| **KILL** — instant | B | Space / Esc |
| Takeoff / Land | A / X | T / L |
| Stabilize ⇄ Alt-hold | Y | 1 / 2 |
| DIRECT ⇄ HOLD | D-pad ◄ ► | M |
| Throttle cap ± 5 % | D-pad ▲ ▼ | [ / ] |

Why this way: ARM on both bumpers physically takes the index fingers **off the triggers**, so "throttle at zero" is
enforced by the hand as well as by software. KILL is the red face button and the biggest key. Nothing uses Ctrl/Alt
(Ctrl+W would close the tab).

## Safety behaviour

| Situation | Behaviour |
|---|---|
| Disarmed / killed | Wire `z = 0.0` (enforced in UI **and** bridge). Sticks, triggers and the throttle caret stay live for pre-arm checks. |
| ARM | 0.8 s deliberate hold, requires throttle 0 + sticks centred. `z` is held at 0 while the 5 ARM packets are sent. One action per hold. |
| KILL | `ABORT (12)` preempts any pending event, 5 packets, `z = 0` immediately, latched. Leaving the latch takes one hold (reset) and a second hold (arm). |
| Throttle cap | Default 70 %, full trigger = cap. Clamped again in the bridge. |
| **Controller disconnect** | Uplink never pauses. Roll/pitch/yaw ease to centre, throttle is **frozen** (DIRECT auto-switches to HOLD at the current value), alarm frame + banner + beeps. Keyboard is always live and continues from the frozen value. After the grace time (2 s, tunable) with no pilot input: descent at 10 %/s; W/S cancels it. |
| Controller reconnect | Authority fades in over 0.4 s, button edges are swallowed (a held B still kills), throttle untouched. |
| DIRECT ⇄ HOLD in flight | → HOLD captures the live value. → DIRECT waits until RT matches the held value (±5 %). |
| Key repeat | `event.repeat` is dropped entirely; axes come from a key-state set with attack/release ramps. Window blur releases all keys. |
| UI frozen / tab hidden / browser closed | Bridge: centre attitude, hold throttle 1.5 s, descend 10 %/s, then latch KILL. |
| Bridge restarted while armed | UI drops to KILLED; ARMED is never inherited. |
| Any output | Slew-limited, finite-checked, range-clamped. |

## Verify against the firmware before first flight

- **Axis signs.** Assumed: stick right = `+x`, stick forward = `+y`, yaw right = `+yaw`. Flip per axis under TUNE.
- **Disarm.** The event table has no disarm ID, so a normal disarm also sends `ABORT_CMD (12)`.
- **Throttle in ALT-HOLD.** The groundstation always sends `z` in `[0, cap]`; how the firmware interprets it in alt-hold is not specified here.
- STAB / ALT-HOLD on screen means *last command sent* — unconfirmed until telemetry exists.

## Plugging in telemetry and logging later

- **Downlink `14551`:** the bridge already listens. Implement `decode_telemetry()` in `bridge.py` (return a flat dict);
  it arrives in every status frame as `tlm.data` (typed in `link.ts`) and the footer renders it. Nothing is simulated today.
- **CSV flight log:** REC button or `--log` writes `logs/flight_*.csv` at 50 rows/s (`seq, x, y, z, yaw, mode, armed, killed, failsafe, tlm_hex`).
  The raw telemetry datagram already lands in `tlm_hex`.
