import { useRef, useState } from 'react';
import { S, bump, cfg, setCfg, setTarget, type Cfg } from '../core/engine';
import { link } from '../core/link';
import { useFrame, useSnap } from './hooks';

/** Connection alerts — full-viewport pulsing frame + banner. Impossible to miss, never blocks KILL. */
export function Alerts() {
  useSnap();
  const sub = useRef<HTMLDivElement>(null);
  const armed = S.arm === 'ARMED';
  const linkLost = link.everUp && !link.up;
  const padLost = S.pad.lost;

  useFrame((t) => {
    if (!sub.current || !S.pad.lost || linkLost) return;
    let s = 'KEYBOARD LIVE · PAD RECONNECTS AUTOMATICALLY';
    if (S.arm === 'ARMED') {
      const left = cfg.grace - (t - S.pad.lostAt) / 1000;
      if (S.fs === 'DESCEND') s = 'AUTO DESCENT −10 %/s · W/S TAKES OVER';
      else if (S.fsCancel) s = 'KEYBOARD HAS THROTTLE';
      else if (S.thrMode === 'HOLD' && cfg.descent && left > 0) s = `THROTTLE HELD · DESCENT IN ${left.toFixed(1)} s · W/S TAKES OVER`;
      else s = 'THROTTLE HELD · KEYBOARD LIVE';
    }
    if (sub.current.textContent !== s) sub.current.textContent = s;
  });

  const a = link.superseded
    ? { title: 'TAB REPLACED', sub: 'ANOTHER GROUNDSTATION TAB IS ACTIVE · CLOSE THIS TAB', hot: false }
    : linkLost
      ? { title: 'BRIDGE LOST', sub: 'UPLINK ON BRIDGE FAILSAFE · RESTART start.bat', hot: true }
      : padLost
        ? { title: 'CONTROLLER LOST', sub: '', hot: armed }
        : !S.focus
          ? { title: 'WINDOW UNFOCUSED', sub: 'KEYBOARD OFF · CLICK TO RESUME', hot: false }
          : null;
  if (!a) return null;
  const c = a.hot ? 'var(--color-kill)' : 'var(--color-warn)';

  return (
    <>
      <div className="alarm pointer-events-none fixed inset-0 z-40" style={{ ['--alarm' as string]: c }} />
      <div role="alert" className="drop pointer-events-none fixed left-1/2 top-16 z-40 w-max max-w-[92vw] -translate-x-1/2 text-center" style={{ background: c, color: '#08090a' }}>
        <div className="flex items-stretch">
          <span className="w-3 shrink-0" style={{ background: 'repeating-linear-gradient(135deg,#08090a 0 6px,transparent 6px 12px)' }} />
          <div className="px-6 py-2.5">
            <div className="text-2xl font-semibold tracking-[0.24em]">{a.title}</div>
            <div ref={sub} className="mt-1 text-[11px] tracking-[0.16em]">
              {a.sub}
            </div>
          </div>
          <span className="w-3 shrink-0" style={{ background: 'repeating-linear-gradient(135deg,#08090a 0 6px,transparent 6px 12px)' }} />
        </div>
      </div>
    </>
  );
}

const MAP: [string, string[], string[]][] = [
  ['ROLL · PITCH', ['R-STICK'], ['←', '→', '↑', '↓']],
  ['YAW', ['L-STICK ↔'], ['A', 'D']],
  ['THROTTLE · DIRECT', ['RT'], ['W']],
  ['CLIMB · HOLD', ['L-STICK ↕'], ['W', 'S']],
  ['PRECISION', ['LT'], ['SHIFT']],
  ['ARM · DISARM  hold', ['LB', 'RB'], ['R']],
  ['KILL', ['B'], ['SPACE', 'ESC']],
  ['TAKEOFF', ['A'], ['T']],
  ['LAND', ['X'], ['L']],
  ['STAB ⇄ ALT HOLD', ['Y'], ['1', '2']],
  ['DIRECT ⇄ HOLD', ['D-PAD ◄ ►'], ['M']],
  ['CAP ± 5', ['D-PAD ▲ ▼'], ['[', ']']],
];

export function Legend() {
  useSnap();
  if (!S.legend) return null;
  const close = () => {
    S.legend = false;
    bump();
  };
  return (
    <div className="fixed inset-0 z-30 grid place-items-center bg-bg/80 p-4 backdrop-blur-sm" onClick={close}>
      <div className="drop w-full max-w-xl border border-line bg-panel">
        <div className="grid grid-cols-[1.3fr_1fr_1fr] gap-px bg-line">
          {['CONTROL MAP', 'XBOX', 'KEYBOARD'].map((h) => (
            <div key={h} className="lbl bg-panel px-3 py-2.5 !text-fg">
              {h}
            </div>
          ))}
          {MAP.map(([fn, pad, key]) => (
            <div key={fn} className="contents">
              <div className={`bg-panel px-3 py-2 text-[12px] tracking-[0.12em] ${fn === 'KILL' ? 'text-kill' : ''}`}>{fn}</div>
              <div className="flex flex-wrap items-center gap-1 bg-panel px-3 py-1.5">
                {pad.map((k) => (
                  <span key={k} className="key">
                    {k}
                  </span>
                ))}
              </div>
              <div className="flex flex-wrap items-center gap-1 bg-panel px-3 py-1.5">
                {key.map((k) => (
                  <span key={k} className="key">
                    {k}
                  </span>
                ))}
              </div>
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}

function Slide({ label, k, min, max, step, fmt }: { label: string; k: 'cap' | 'dz' | 'expo' | 'kb' | 'grace'; min: number; max: number; step: number; fmt: (v: number) => string }) {
  return (
    <label className="grid grid-cols-[92px_1fr_44px] items-center gap-3">
      <span className="lbl">{label}</span>
      <input type="range" tabIndex={-1} min={min} max={max} step={step} value={cfg[k]} onChange={(e) => setCfg({ [k]: +e.target.value } as Partial<Cfg>)} />
      <span className="num text-right text-[12px]">{fmt(cfg[k])}</span>
    </label>
  );
}

function Flag({ label, k }: { label: string; k: 'descent' | 'invR' | 'invP' | 'invY' | 'sound' }) {
  return (
    <button className={`cursor-pointer border px-2 py-1.5 text-[11px] tracking-[0.14em] ${cfg[k] ? 'border-fg bg-fg text-bg' : 'border-line text-mute hover:text-fg'}`} onClick={() => setCfg({ [k]: !cfg[k] } as Partial<Cfg>)}>
      {label}
    </button>
  );
}

export function Settings({ open }: { open: boolean }) {
  useSnap();
  const [addr, setAddr] = useState('');
  if (!open) return null;
  const apply = () => {
    const [h, p] = addr.trim().split(':');
    const port = p ? parseInt(p, 10) : 14550;
    if (/^\d{1,3}(\.\d{1,3}){3}$/.test(h) && port > 0 && port < 65536) {
      setTarget(h, port);
      setAddr('');
    }
  };
  const pc = (v: number) => `${Math.round(v * 100)}%`;
  return (
    <div className="drop fixed right-0 top-[45px] z-30 w-[320px] max-w-full space-y-3 border border-line bg-panel p-4 shadow-2xl">
      <Slide label="THROTTLE CAP" k="cap" min={0.1} max={1} step={0.05} fmt={pc} />
      <Slide label="DEADZONE" k="dz" min={0.02} max={0.25} step={0.01} fmt={pc} />
      <Slide label="EXPO" k="expo" min={0} max={0.8} step={0.05} fmt={pc} />
      <Slide label="KEY THROW" k="kb" min={0.2} max={1} step={0.05} fmt={pc} />
      <Slide label="LOSS GRACE" k="grace" min={0.5} max={10} step={0.5} fmt={(v) => `${v.toFixed(1)}s`} />
      <div className="flex flex-wrap gap-1.5 border-t border-line pt-3">
        <Flag label="AUTO DESCENT" k="descent" />
        <Flag label="SOUND" k="sound" />
        <Flag label="INV ROLL" k="invR" />
        <Flag label="INV PITCH" k="invP" />
        <Flag label="INV YAW" k="invY" />
      </div>
      <div className="flex gap-1.5 border-t border-line pt-3">
        <input
          type="text"
          value={addr}
          onChange={(e) => setAddr(e.target.value)}
          onKeyDown={(e) => e.key === 'Enter' && apply()}
          placeholder="custom target  ip:port"
          spellCheck={false}
          className="num min-w-0 flex-1 border border-line bg-bg px-2 py-1.5 text-[12px] outline-none placeholder:text-mute focus:border-fg"
        />
        <button className="cursor-pointer border border-line px-3 text-[11px] tracking-[0.14em] hover:border-fg" onClick={apply}>
          SET
        </button>
      </div>
    </div>
  );
}
