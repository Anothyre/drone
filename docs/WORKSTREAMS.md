# V2 Parallel Workstreams & Ownership Charter

Rules for running multiple Antigravity conversations in parallel inside `c:\Users\Felix\Documents\GitHub\drone` on branch `v2` without file, Git, or hardware collisions.

---

## 1. Workstream Ownership Matrix

| Workstream | Exclusive File Paths | Hardware / Port Access | Never Touch |
|---|---|---|---|
| **`[V2 Firmware]`** | `firmware/` | Exclusive access to **`COM10`** (flash, reset, serial monitor, JTAG) | `groundstation/`, `sim/`, `docs/CONTROL_DESIGN.md`, `docs/PROTOCOL.md` |
| **`[V2 Cockpit]`** | `groundstation/`, `docs/PROTOCOL.md` | Localhost UDP (`127.0.0.1`) & Wi-Fi UDP only | **`COM10`**, `firmware/`, `sim/` |
| **`[V2 Control Lab]`** | `docs/CONTROL_DESIGN.md`, `sim/` | Pure host CPU/Python/C++ unit tests & simulation | **`COM10`**, `firmware/`, `groundstation/` |
| **`[V2 HQ]`** | `README.md`, `docs/HARDWARE_V3.md`, `docs/WORKSTREAMS.md` | Cross-stream architecture & integration reviews | Uncoordinated edits in stream-owned folders |

---

## 2. Shared-Worktree Git Rules (Mandatory)

1. **Stay on `v2`**: Never run `git checkout <branch>`, `git switch`, `git reset`, `git clean`, or `git stash` while other chats are active.
2. **Path-scoped staging only**: Never run `git add -A`, `git add .`, or `git commit -a`. Always stage only your owned paths:
   - `[V2 Firmware]`: `git add firmware/`
   - `[V2 Cockpit]`: `git add groundstation/ docs/PROTOCOL.md`
   - `[V2 Control Lab]`: `git add docs/CONTROL_DESIGN.md sim/`
   - `[V2 HQ]`: `git add README.md docs/HARDWARE_V3.md docs/WORKSTREAMS.md`
3. **Pull before pushing**: Run `git pull --rebase origin v2` if remote `v2` advanced.

---

## 3. Wire Protocol Baseline

- **Uplink (`boden.py` -> Drone, UDP port `14550`, `50 Hz`)**: 29-byte little-endian `control_packet_t` (`<I H I f f f f B H`, magic `0x44524F4E`, CRC-16-IBM `0xFFFF` / `0xA001`). Do not change this struct without updating `docs/PROTOCOL.md` and syncing `[V2 Firmware]` + `[V2 Cockpit]`.
- **Downlink (Drone -> `boden.py`, UDP port `14551`)**: Defined in `docs/PROTOCOL.md`.
