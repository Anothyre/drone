import { useRef, useState } from 'react';
import { S, cfg, setCfg } from '../core/engine';
import { liveTlm } from '../core/link';
import { pct, sgn, useFrame, useSnap } from './hooks';

const STATE_COLOR = { SAFE: 'var(--color-fg)', ARMED: 'var(--color-hot)', KILLED: 'var(--color-kill)' } as const;
const FC_STATES = [
  ['DISARMED', '!text-mute'],
  ['ARMED', '!text-ok'],
  ['CALIB', '!text-warn'],
  ['FAILSAFE', '!text-kill'],
] as const;

const deg = (v: number) => `${v < 0 ? '−' : '+'}${Math.abs(v).toFixed(1).padStart(4, '0')}°`;

/** Live telemetry attitude (UDP 14551) when online, falling back to commanded setpoint. */
export function Horizon() {
  useSnap();
  const [showCmd, setShowCmd] = useState(false);
  const world = useRef<SVGGElement>(null);
  const ptr = useRef<SVGGElement>(null);
  const yaw = useRef<SVGRectElement>(null);
  const tR = useRef<HTMLSpanElement>(null);
  const tP = useRef<HTMLSpanElement>(null);
  const tY = useRef<HTMLSpanElement>(null);

  useFrame(() => {
    const tlm = !showCmd ? liveTlm() : null;
    if (tlm) {
      const clampedPitch = Math.max(-45, Math.min(45, tlm.pitch));
      const clampedRoll = Math.max(-35, Math.min(35, -tlm.roll));
      const yawRate = Math.max(-1, Math.min(1, tlm.gz / 90));
      world.current?.setAttribute('transform', `rotate(${(-tlm.roll).toFixed(2)}) translate(0 ${(clampedPitch * 2.4).toFixed(1)})`);
      ptr.current?.setAttribute('transform', `rotate(${clampedRoll.toFixed(2)})`);
      if (yaw.current) {
        yaw.current.setAttribute('x', (yawRate < 0 ? yawRate * 120 : 0).toFixed(1));
        yaw.current.setAttribute('width', Math.abs(yawRate * 120).toFixed(1));
      }
      if (tR.current) tR.current.textContent = deg(tlm.roll);
      if (tP.current) tP.current.textContent = deg(tlm.pitch);
      if (tY.current) tY.current.textContent = `${tlm.yaw < 0 ? '−' : '+'}${Math.abs(tlm.yaw).toFixed(1).padStart(5, '0')}°`;
      return;
    }

    const o = S.out;
    const r = o.x * (cfg.invR ? -1 : 1);
    const p = o.y * (cfg.invP ? -1 : 1);
    const y = o.yaw * (cfg.invY ? -1 : 1);
    world.current?.setAttribute('transform', `rotate(${(-r * 30).toFixed(2)}) translate(0 ${(-p * 64).toFixed(1)})`);
    ptr.current?.setAttribute('transform', `rotate(${(-r * 30).toFixed(2)})`);
    if (yaw.current) {
      yaw.current.setAttribute('x', (y < 0 ? y * 120 : 0).toFixed(1));
      yaw.current.setAttribute('width', Math.abs(y * 120).toFixed(1));
    }
    if (tR.current) tR.current.textContent = sgn(o.x);
    if (tP.current) tP.current.textContent = sgn(o.y);
    if (tY.current) tY.current.textContent = sgn(o.yaw);
  });

  const col = STATE_COLOR[S.arm];
  const killed = S.arm === 'KILLED';
  const tlm = liveTlm();
  const fcState = tlm ? FC_STATES[tlm.state] ?? [`ST ${tlm.state}`, 'text-mute'] : null;

  return (
    <div className="relative min-h-[300px] overflow-hidden bg-bg">
      <svg viewBox="-300 -200 600 400" className="absolute inset-0 h-full w-full" style={{ opacity: killed ? 0.35 : S.arm === 'SAFE' ? 0.7 : 1, transition: 'opacity .25s' }}>
        <defs>
          <linearGradient id="sky" x1="0" y1="0" x2="0" y2="1">
            <stop offset="0.4" stopColor="#0a1116" />
            <stop offset="1" stopColor="#1d3946" />
          </linearGradient>
          <linearGradient id="gnd" x1="0" y1="0" x2="0" y2="1">
            <stop offset="0" stopColor="#3b2412" />
            <stop offset="0.6" stopColor="#110a05" />
          </linearGradient>
        </defs>
        <g ref={world}>
          <rect x="-1500" y="-1500" width="3000" height="1500" fill="url(#sky)" />
          <rect x="-1500" y="0" width="3000" height="1500" fill="url(#gnd)" />
          <line x1="-1500" x2="1500" stroke="#e9e6df" strokeWidth="1.5" />
          {[-6, -5, -4, -3, -2, -1, 1, 2, 3, 4, 5, 6].map((i) => {
            const long = i % 2 === 0;
            const w = long ? 46 : 20;
            return (
              <g key={i} opacity="0.55">
                <line x1={-w} x2={w} y1={-i * 16} y2={-i * 16} stroke="#e9e6df" strokeWidth="1" />
                {long && (
                  <text x={w + 8} y={-i * 16 + 3} fontSize="9" fill="#e9e6df" fontFamily="var(--font-mono)">
                    {Math.abs(i) * 25}
                  </text>
                )}
              </g>
            );
          })}
        </g>

        {/* roll scale */}
        <g stroke="#e9e6df" strokeWidth="1" opacity="0.7">
          {[-30, -20, -10, 0, 10, 20, 30].map((a) => (
            <line key={a} y1="-160" y2={a % 30 === 0 ? -174 : -168} transform={`rotate(${a})`} />
          ))}
        </g>
        <g ref={ptr}>
          <path d="M0 -158 l-7 12 h14 z" fill={col} />
        </g>

        {/* fixed reference */}
        <g stroke={col} strokeWidth="3" fill="none" strokeLinecap="square">
          <path d="M-120 0 H-44 V12" />
          <path d="M120 0 H44 V12" />
          <rect x="-3" y="-3" width="6" height="6" fill={col} stroke="none" />
        </g>

        {/* yaw rate command */}
        <g transform="translate(0 164)">
          <rect x="-120" y="-1" width="240" height="2" fill="#e9e6df" opacity="0.25" />
          <rect ref={yaw} y="-4" height="8" fill={col} />
          <rect x="-0.75" y="-8" width="1.5" height="16" fill="#e9e6df" />
          <rect x="-120.75" y="-5" width="1.5" height="10" fill="#e9e6df" opacity="0.5" />
          <rect x="119.25" y="-5" width="1.5" height="10" fill="#e9e6df" opacity="0.5" />
        </g>
      </svg>

      {killed && (
        <div className="hazard pointer-events-none absolute inset-0 grid place-items-center">
          <div className="border-2 border-kill bg-bg/80 px-6 py-2 text-3xl tracking-[0.3em] text-kill">KILLED</div>
        </div>
      )}

      <button
        type="button"
        onClick={() => tlm && setShowCmd((v) => !v)}
        className={`pointer-events-auto absolute left-3 top-3 flex items-center gap-2 ${tlm ? 'cursor-pointer' : 'cursor-default'}`}
        title={tlm ? 'Click to toggle between live telemetry and commanded setpoint' : undefined}
      >
        {tlm && !showCmd ? (
          <>
            <span className="lbl !text-fg">LIVE ATTITUDE</span>
            <span className="lbl border border-ok/60 px-1.5 py-1 !text-ok">TELM · :14551</span>
          </>
        ) : tlm && showCmd ? (
          <>
            <span className="lbl !text-fg">CMD ATTITUDE</span>
            <span className="lbl border border-line px-1.5 py-1">SETPOINT · CLICK FOR LIVE</span>
          </>
        ) : (
          <>
            <span className="lbl !text-fg">CMD ATTITUDE</span>
            <span className="lbl border border-line px-1.5 py-1">SETPOINT · NO TELEMETRY</span>
          </>
        )}
      </button>
      <div className="pointer-events-none absolute right-3 top-3 text-right">
        <div className="lbl">FLT CMD</div>
        <div className="mt-1 text-lg tracking-[0.14em]">{S.fltMode === 'STAB' ? 'STABILIZE' : 'ALT HOLD'}</div>
        {fcState && <div className={`lbl mt-1 ${fcState[1]}`}>FC · {fcState[0]}</div>}
      </div>
      <div className="pointer-events-none absolute inset-x-3 bottom-3 flex items-end justify-between">
        <Readout label="ROLL" r={tR} />
        <Readout label="YAW" r={tY} />
        <Readout label="PITCH" r={tP} right />
      </div>
    </div>
  );
}

function Readout({ label, r, right }: { label: string; r: React.RefObject<HTMLSpanElement | null>; right?: boolean }) {
  return (
    <div className={right ? 'text-right' : ''}>
      <div className="lbl">{label}</div>
      <span ref={r} className="num mt-1 block text-xl leading-none">
        +0.00
      </span>
    </div>
  );
}

/** Throttle: solid = wire z (interlocked), caret = live pilot input, hatched = above cap. */
export function ThrottleTape() {
  useSnap();
  const fill = useRef<HTMLDivElement>(null);
  const ghost = useRef<HTMLDivElement>(null);
  const num = useRef<HTMLSpanElement>(null);
  const climb = useRef<HTMLDivElement>(null);

  useFrame(() => {
    const z = S.out.z;
    const raw = S.thrMode === 'DIRECT' && !S.pickup ? S.raw.thr * cfg.cap : S.hold;
    if (fill.current) fill.current.style.transform = `scaleY(${z.toFixed(4)})`;
    if (ghost.current) ghost.current.style.bottom = `${(raw * 100).toFixed(2)}%`;
    if (num.current) num.current.textContent = pct(z);
    if (climb.current) {
      const c = S.thrMode === 'HOLD' ? S.raw.climb : 0;
      climb.current.style.transform = `scaleY(${c.toFixed(3)})`;
      climb.current.style.opacity = c === 0 ? '0' : '1';
    }
  });

  const armed = S.arm === 'ARMED';
  const cap = cfg.cap;
  return (
    <div className="flex min-h-0 flex-col bg-bg p-3">
      <div className="flex items-center justify-between">
        <span className="lbl !text-fg">THR</span>
        <span className="lbl">{S.thrMode}</span>
      </div>

      <div className="relative my-3 min-h-[150px] flex-1">
        <div className="absolute inset-y-0 left-7 right-5 overflow-hidden border border-line bg-panel">
          <div className="hazard absolute inset-x-0 top-0 border-b border-kill" style={{ height: `${(1 - cap) * 100}%` }} />
          <div ref={fill} className="absolute inset-0 origin-bottom" style={{ background: armed ? 'var(--color-hot)' : 'var(--color-mute)', transform: 'scaleY(0)' }} />
          {/* climb-rate input (HOLD) */}
          <div ref={climb} className="absolute inset-x-0 bottom-1/2 h-1/4 origin-bottom bg-fg/30" style={{ transform: 'scaleY(0)' }} />
        </div>
        {[0, 0.25, 0.5, 0.75, 1].map((t) => (
          <span key={t} className="num absolute left-0 translate-y-1/2 text-[9px] text-mute" style={{ bottom: `${t * 100}%` }}>
            {t * 100}
          </span>
        ))}
        {/* live input caret — moves even while disarmed so every axis can be verified */}
        <div ref={ghost} className="absolute left-5 right-0 h-0 translate-y-1/2" style={{ bottom: 0 }}>
          <div className="absolute inset-x-2 top-0 h-px -translate-y-1/2 bg-fg" />
          <div className="absolute right-0 top-0 h-0 w-0 -translate-y-1/2 border-y-[5px] border-r-[7px] border-y-transparent border-r-fg" />
        </div>
        <span className="num absolute right-6 -translate-y-full pr-1 text-[9px] text-kill" style={{ top: `${(1 - cap) * 100}%` }}>
          CAP
        </span>
      </div>

      <div className="flex items-baseline gap-1">
        <span ref={num} className="num text-4xl leading-none xl:text-5xl" style={{ color: armed ? 'var(--color-hot)' : undefined }}>
          00
        </span>
        <span className="lbl">% Z</span>
      </div>
      <div className="mt-3 flex items-center justify-between border-t border-line pt-2">
        <span className="lbl">CAP</span>
        <div className="flex items-center gap-1">
          <button className="key cursor-pointer hover:border-fg" onClick={() => setCfg({ cap: cap - 0.05 })} aria-label="Lower throttle cap">
            −
          </button>
          <span className="num w-8 text-center text-sm">{pct(cap)}</span>
          <button className="key cursor-pointer hover:border-fg" onClick={() => setCfg({ cap: cap + 0.05 })} aria-label="Raise throttle cap">
            +
          </button>
        </div>
      </div>
    </div>
  );
}
