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
