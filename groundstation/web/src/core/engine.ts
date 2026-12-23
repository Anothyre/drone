// Control engine — 100 Hz, independent of rendering.
// input (pad + keyboard) → shaping → throttle model → arm state machine → interlock → link
import { EV, Packetizer } from './protocol';
import { link, liveTlm, type TelemetryData } from './link';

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
  killReason: '',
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
  S.killReason = why;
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
    S.killReason = '';
    note('LATCH RESET');
    beep(520, 60);
  } else if (S.arm === 'SAFE') {
    S.arm = 'ARMED';
    S.killReason = '';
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

function fcRefuseReason(t: TelemetryData): string | null {
  if (!(t.flags & 1)) return 'FC: NO IMU';
  if (Math.abs(t.roll) > 15 || Math.abs(t.pitch) > 15) {
    return `FC: TILT ${Math.round(Math.max(Math.abs(t.roll), Math.abs(t.pitch)))}° (>15°)`;
  }
  if ((t.flags & 8) && t.vbat < 13.2) return `FC: LOW BATT ${t.vbat.toFixed(1)}V`;
  if (!(t.flags & 4)) return 'FC: NO RC LINK';
  return null;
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
  const tlm = liveTlm();
  if (S.arm === 'ARMED' && now - armedAt > 700 && tlm) {
    if (tlm.state === 3) kill('FC FAILSAFE');
    else if (tlm.state === 0) kill(fcRefuseReason(tlm) ?? 'FC DISARMED');
    else if (tlm.state === 2) kill('FC CALIBRATING');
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
