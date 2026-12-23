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
