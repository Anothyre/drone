import { useRef } from 'react';
import { S } from '../core/engine';
import { link } from '../core/link';
import { useFrame, useSnap, useTicker } from './hooks';

// label, offset, length — the exact 29-byte layout from the firmware spec
const FIELDS: [string, number, number][] = [
  ['MAGIC', 0, 4],
  ['SEQ', 4, 2],
  ['T·MS', 6, 4],
  ['X ROLL', 10, 4],
  ['Y PITCH', 14, 4],
  ['Z THR', 18, 4],
  ['YAW', 22, 4],
  ['MODE', 26, 1],
  ['CRC16', 27, 2],
];
const HEX = Array.from({ length: 256 }, (_, i) => i.toString(16).padStart(2, '0').toUpperCase());

/** Live view of the actual bytes on the wire + the (future) downlink slot. */
export function PacketStrip() {
  useSnap();
  useTicker(500);
  const cells = useRef<(HTMLSpanElement | null)[]>([]);
  const frame = useRef(0);

  useFrame(() => {
    if (frame.current++ % 4) return; // ~15 Hz: readable, still alive
    const b = S.tx.bytes;
    FIELDS.forEach(([, off, len], i) => {
      const el = cells.current[i];
      if (!el) return;
      let s = '';
      for (let k = 0; k < len; k++) s += (k ? ' ' : '') + HEX[b[off + k] ?? 0];
      if (el.textContent !== s) el.textContent = s;
      if (i === 7) el.style.color = S.tx.mode === 12 ? 'var(--color-kill)' : S.tx.mode ? 'var(--color-hot)' : '';
      if (i === 5) el.style.color = S.out.z > 0 ? 'var(--color-hot)' : '';
    });
  });

  const st = link.up ? link.st : null;
  const tlm = st?.tlm;
  return (
    <footer className="flex items-stretch gap-px overflow-x-auto border-t border-line bg-line">
      <div className="flex shrink-0 flex-col justify-center gap-1.5 bg-bg px-3 py-2">
        <span className="lbl !text-fg">UPLINK · 29 B · 50 Hz</span>
        <span className="lbl">{link.up ? `UDP → ${S.target.host}:${S.target.port}` : 'PREVIEW · NOT SENT'}</span>
      </div>
      {FIELDS.map(([name], i) => (
        <div key={name} className="flex shrink-0 flex-col justify-center gap-1.5 bg-bg px-2.5 py-2">
          <span className="lbl">{name}</span>
          <span
            ref={(el) => {
              cells.current[i] = el;
            }}
            className={`num text-[11px] leading-none ${i === 0 || i === 8 ? 'text-mute' : ''}`}
          >
            00
          </span>
        </div>
      ))}
      <div className="flex min-w-[220px] flex-1 flex-col justify-center gap-1.5 bg-bg px-3 py-2">
        <span className="lbl !text-fg">DOWNLINK · :14551</span>
        {tlm && tlm.n > 0 ? (
          <span className="num truncate text-[11px] leading-none">
            {tlm.n} PKT · {tlm.age?.toFixed(1)}s{' '}
            {tlm.data && <span className="text-ok">RX {tlm.data.rx_pps}pps </span>}
            <span className="text-mute">
              {tlm.data
                ? Object.entries(tlm.data)
                    .map(([k, v]) => `${k}=${v}`)
                    .join('  ')
                : tlm.hex.slice(0, 32).toUpperCase()}
            </span>
          </span>
        ) : (
          <span className="lbl">{st ? 'LISTENING · NO TELEMETRY' : 'NO BRIDGE'}</span>
        )}
      </div>
    </footer>
  );
}
