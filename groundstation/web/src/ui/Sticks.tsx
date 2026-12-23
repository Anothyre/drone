import { useRef } from 'react';
import { S, cfg } from '../core/engine';
import { liveTlm } from '../core/link';
import { useFrame, useSnap, useTicker } from './hooks';

const FLAG_BITS: [number, string][] = [
  [0, 'IMU'],
  [1, 'BARO'],
  [2, 'RC'],
  [3, 'BATT'],
  [4, 'GPS'],
  [5, 'WIFI'],
  [6, 'NDOF'],
];

/** Ring = physical stick, dot = shaped command (pad + keyboard). Live even while disarmed. */
function Scope({ side }: { side: 'L' | 'R' }) {
  const ring = useRef<SVGCircleElement>(null);
  const dot = useRef<SVGRectElement>(null);
  const tail = useRef<SVGLineElement>(null);

  useFrame(() => {
    const P = S.pad, R = S.raw;
    const px = side === 'L' ? P.lx : P.rx;
    const py = side === 'L' ? P.ly : P.ry;
    const cx = (side === 'L' ? R.yaw : R.roll) * 44;
    const cy = side === 'L' && P.rc && S.thrMode === 'DIRECT'
      ? -(R.thr * 2 - 1) * 44
      : -(side === 'L' ? R.climb : R.pitch) * 44;
    ring.current?.setAttribute('cx', (px * 44).toFixed(1));
    ring.current?.setAttribute('cy', (py * 44).toFixed(1));
    ring.current?.setAttribute('opacity', P.on ? '1' : '0');
    dot.current?.setAttribute('x', (cx - 3.5).toFixed(1));
    dot.current?.setAttribute('y', (cy - 3.5).toFixed(1));
    tail.current?.setAttribute('x2', cx.toFixed(1));
    tail.current?.setAttribute('y2', cy.toFixed(1));
  });

  const [a, b] = side === 'L' ? ['YAW', S.thrMode === 'HOLD' ? 'CLIMB' : S.pad.rc ? 'THR' : '—'] : ['ROLL', 'PITCH'];
  return (
    <div className="flex-1">
      <svg viewBox="-56 -56 112 112" className="mx-auto block w-full max-w-[150px]">
        <rect x="-50" y="-50" width="100" height="100" fill="var(--color-panel)" stroke="var(--color-line)" />
        <circle r="44" fill="none" stroke="var(--color-line)" />
        <circle r={Math.max(2, cfg.dz * 44)} fill="none" stroke="var(--color-line)" strokeDasharray="2 2" />
        <path d="M-50 0H50M0 -50V50" stroke="var(--color-line)" />
        <line ref={tail} stroke="var(--color-ok)" strokeWidth="1" opacity="0.5" />
        <circle ref={ring} r="6" fill="none" stroke="var(--color-fg)" strokeWidth="1" />
        <rect ref={dot} width="7" height="7" fill="var(--color-ok)" />
      </svg>
      <div className="mt-2 flex justify-between px-1">
        <span className="lbl">↔ {a}</span>
        <span className="lbl">↕ {b}</span>
      </div>
    </div>
  );
}

function Trigger({ name, role, pick }: { name: string; role: string; pick: () => number }) {
  const bar = useRef<HTMLDivElement>(null);
  useFrame(() => {
    if (bar.current) bar.current.style.transform = `scaleX(${pick().toFixed(3)})`;
  });
  return (
    <div className="flex-1">
      <div className="mb-1.5 flex justify-between">
        <span className="lbl !text-fg">{name}</span>
        <span className="lbl">{role}</span>
      </div>
      <div className="h-2 border border-line bg-panel">
        <div ref={bar} className="h-full origin-left bg-fg" style={{ transform: 'scaleX(0)' }} />
      </div>
    </div>
  );
}

const hhmmss = (t: number) => new Date(t).toTimeString().slice(0, 8);

function TelemetryBlock() {
  useTicker(200);
  const bars = useRef<(HTMLDivElement | null)[]>([]);
  const vals = useRef<(HTMLSpanElement | null)[]>([]);

  useFrame(() => {
    const t = liveTlm();
    const ms = t ? [t.m1, t.m2, t.m3, t.m4] : [1000, 1000, 1000, 1000];
    for (let i = 0; i < 4; i++) {
      const b = bars.current[i];
      const v = vals.current[i];
      const norm = t ? Math.max(0, Math.min(1, (ms[i] - 1000) / 1000)) : 0;
      if (b) {
        b.style.transform = `scaleX(${norm.toFixed(3)})`;
        b.style.background = norm > 0.85 ? 'var(--color-kill)' : norm > 0.65 ? 'var(--color-warn)' : 'var(--color-ok)';
      }
      if (v) v.textContent = t ? String(ms[i]) : '----';
    }
  });

  const t = liveTlm();
  const flags = t ? t.flags : 0;
  const battClass = !t
    ? 'text-mute'
    : t.vbat >= 14.8
      ? 'text-ok'
      : t.vbat >= 13.8
        ? 'text-warn'
        : 'text-kill';

  return (
    <div className="border-t border-line pt-3">
      <div className="mb-2 flex items-center justify-between gap-2">
        <span className="lbl !text-fg">TELEMETRY</span>
        <span className="lbl">{t ? `RX ${t.rx_pps} PPS` : 'OFFLINE'}</span>
      </div>

      <div className="mb-2.5 flex flex-wrap gap-1">
        {FLAG_BITS.map(([bit, name]) => {
          const on = !!t && (flags & (1 << bit)) !== 0;
          return (
            <span
              key={name}
              className={`num border px-1 py-0.5 text-[9px] leading-none tracking-[0.08em] ${
                on ? 'border-ok/60 text-ok' : 'border-line text-mute/40'
              }`}
            >
              {name}
            </span>
          );
        })}
      </div>

      <div className="mb-2.5 grid grid-cols-4 gap-2">
        <div>
          <div className="lbl">BATT</div>
          <div className={`num mt-1 text-[13px] leading-none ${battClass}`}>{t ? `${t.vbat.toFixed(2)}V` : '--'}</div>
          {t && <div className="num mt-0.5 text-[9px] text-mute">{(t.vbat / 4).toFixed(2)}/c</div>}
        </div>
        <div>
          <div className="lbl">CURR</div>
          <div className={`num mt-1 text-[13px] leading-none ${t ? 'text-fg' : 'text-mute'}`}>{t ? `${t.curr.toFixed(2)}A` : '--'}</div>
        </div>
        <div>
          <div className="lbl">ALT</div>
          <div className={`num mt-1 text-[13px] leading-none ${t ? 'text-fg' : 'text-mute'}`}>
            {t ? `${t.alt >= 0 ? '+' : ''}${t.alt.toFixed(2)}m` : '--'}
          </div>
        </div>
        <div>
          <div className="lbl">TEMP</div>
          <div className={`num mt-1 text-[13px] leading-none ${t ? 'text-fg' : 'text-mute'}`}>{t ? `${t.temp.toFixed(1)}°` : '--'}</div>
        </div>
      </div>

      <div className="grid grid-cols-4 gap-2">
        {[0, 1, 2, 3].map((i) => (
          <div key={i}>
            <div className="mb-1 flex justify-between">
              <span className="lbl">M{i + 1}</span>
              <span
                ref={(el) => {
                  vals.current[i] = el;
                }}
                className="num text-[9px] leading-none text-mute"
              >
                ----
              </span>
            </div>
            <div className="h-1.5 border border-line bg-panel">
              <div
                ref={(el) => {
                  bars.current[i] = el;
                }}
                className="h-full origin-left bg-ok"
                style={{ transform: 'scaleX(0)' }}
              />
            </div>
          </div>
        ))}
      </div>
    </div>
  );
}

export function Sticks() {
  useSnap();
  const direct = S.thrMode === 'DIRECT';
  return (
    <div className="col-span-2 flex min-h-0 flex-col gap-3 overflow-hidden bg-bg p-3 xl:col-span-1">
      <div className="flex items-center justify-between">
        <span className="lbl !text-fg">INPUT</span>
        <span className="lbl flex items-center gap-2">
          <i className="inline-block h-1.5 w-1.5 border border-fg" /> STICK
          <i className="ml-1 inline-block h-1.5 w-1.5 bg-ok" /> CMD
        </span>
      </div>
      <div className="flex gap-3">
        <Scope side="L" />
        <Scope side="R" />
      </div>
      <div className="flex gap-3">
        <Trigger name="LT" role="PRECISION" pick={() => S.raw.fine} />
        <Trigger name="RT" role={direct ? 'THROTTLE' : '—'} pick={() => S.raw.thr} />
      </div>

      <TelemetryBlock />

      <div className="min-h-0 flex-1 overflow-hidden border-t border-line pt-2.5">
        <div className="lbl mb-1.5 !text-fg">EVENTS</div>
        {S.log.length === 0 && <div className="lbl">—</div>}
        <ul className="space-y-1">
          {S.log.map((e, i) => (
            <li key={e.t + e.label + i} className={`num flex items-center gap-2 text-[11px] ${i === 0 ? 'text-fg' : 'text-mute'}`}>
              <span>{hhmmss(e.t)}</span>
              <span className={`flex-1 truncate font-din tracking-[0.1em] ${e.id === 12 ? 'text-kill' : ''}`}>{e.label}</span>
              {e.id > 0 && <span className={`border px-1 ${e.id === 12 ? 'border-kill text-kill' : 'border-line'}`}>{String(e.id).padStart(2, '0')}</span>}
            </li>
          ))}
        </ul>
      </div>
    </div>
  );
}
