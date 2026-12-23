import { useRef } from 'react';
import { S, bump, setLog, setTarget } from '../core/engine';
import { link, liveTlm } from '../core/link';
import { useFrame, useSnap, useTicker } from './hooks';

const Dot = ({ c, blink }: { c: string; blink?: boolean }) => <i className={`inline-block h-2 w-2 shrink-0 ${blink ? 'blink' : ''}`} style={{ background: c }} />;

export function TopBar({ settings, onSettings }: { settings: boolean; onSettings: () => void }) {
  useSnap();
  useTicker(250);
  const seq = useRef<HTMLSpanElement>(null);
  const errSeen = useRef(0);
  useFrame(() => {
    if (seq.current) seq.current.textContent = String(S.tx.seq).padStart(5, '0');
  });

  const st = link.up ? link.st : null;
  const lost = link.everUp && !link.up;
  const armed = S.arm === 'ARMED';
  const { host, port } = S.target;
  const isDrone = host === '192.168.4.1' && port === 14550;
  const isLocal = host === '127.0.0.1' && port === 14550;
  const udpErr = !!st && st.err > errSeen.current;
  if (st) errSeen.current = st.err;
  const P = S.pad;
  const tlm = liveTlm();
  const fcNames = ['DISARMED', 'ARMED', 'CALIB', 'FAILSAFE'] as const;
  const battDot = !tlm ? 'var(--color-line)' : tlm.vbat >= 14.8 ? 'var(--color-ok)' : tlm.vbat >= 13.8 ? 'var(--color-warn)' : 'var(--color-kill)';
  const cell = 'flex items-center gap-2.5 bg-bg px-3 py-2.5';

  return (
    <header className="flex flex-wrap items-stretch gap-px border-b border-line bg-line">
      <div className={cell}>
        <svg viewBox="0 0 20 20" className="h-5 w-5" fill="none" stroke="currentColor" strokeWidth="1.5">
          <path d="M5 5l10 10M15 5L5 15" />
          <circle cx="4" cy="4" r="3" />
          <circle cx="16" cy="4" r="3" />
          <circle cx="4" cy="16" r="3" />
          <circle cx="16" cy="16" r="3" />
        </svg>
        <span className="text-[15px] font-semibold tracking-[0.2em]">TOP/GND</span>
        <span className="lbl">GS · V3</span>
      </div>

      <div className={cell} title={link.url}>
        <Dot c={link.up ? 'var(--color-ok)' : lost ? 'var(--color-kill)' : 'var(--color-warn)'} blink={lost} />
        <span className="text-[12px] tracking-[0.14em]">{link.up ? 'BRIDGE' : lost ? 'BRIDGE LOST' : 'PREVIEW'}</span>
        {!link.up && !lost && <span className="lbl hidden 2xl:inline">NOTHING TRANSMITTED</span>}
      </div>

      <div className={cell}>
        <span className="lbl">TARGET</span>
        <div className={`seg ${armed ? 'pointer-events-none opacity-50' : ''}`}>
          <button className="!px-2.5 !py-1 !text-[11px]" data-on={isDrone} onClick={() => setTarget('192.168.4.1', 14550)}>
            DRONE
          </button>
          <button className="!px-2.5 !py-1 !text-[11px]" data-on={isLocal} onClick={() => setTarget('127.0.0.1', 14550)}>
            LOCAL
          </button>
        </div>
        <span className="num text-[12px] text-mute">
          {host}:{port}
        </span>
      </div>

      <div className={cell} title={st?.errmsg || undefined}>
        <span className="lbl">TX</span>
        <span className="num text-[13px]">
          {S.tx.hz.toFixed(1)}
          <span className="text-mute"> Hz</span>
        </span>
        {st && <span className="num text-[11px] text-mute">±{st.jit.toFixed(1)}ms</span>}
        <span className="lbl">SEQ</span>
        <span ref={seq} className="num text-[13px]">
          00000
        </span>
        {udpErr && <span className="lbl blink !text-warn">UDP SEND ERR</span>}
      </div>

      {tlm && (
        <div className={cell}>
          <Dot c={battDot} blink={tlm.vbat < 13.8} />
          <span className="lbl">BATT</span>
          <span className="num text-[13px]">{tlm.vbat.toFixed(1)}V</span>
          <span className="lbl">FC</span>
          <span className={`text-[11px] tracking-[0.12em] ${tlm.state === 3 ? 'text-kill' : tlm.state === 1 ? 'text-ok' : 'text-mute'}`}>
            {fcNames[tlm.state] ?? `ST${tlm.state}`}
          </span>
        </div>
      )}

      <div className={`${cell} min-w-0 flex-1`}>
        <span className="lbl">INPUT</span>
        <span className="flex min-w-0 items-center gap-2">
          <Dot c={P.on ? 'var(--color-ok)' : P.lost ? 'var(--color-kill)' : 'var(--color-line)'} blink={P.lost} />
          <span className={`truncate text-[12px] tracking-[0.12em] ${P.on ? '' : P.lost ? 'text-kill' : 'text-mute'}`}>{P.on ? P.id.toUpperCase().slice(0, 26) : P.lost ? 'PAD LOST' : 'NO PAD · PRESS A BUTTON'}</span>
        </span>
        <span className="flex items-center gap-2">
          <Dot c={S.kbActive ? 'var(--color-ok)' : S.focus ? 'var(--color-mute)' : 'var(--color-warn)'} />
          <span className={`text-[12px] tracking-[0.12em] ${S.focus ? '' : 'text-warn'}`}>KEYS</span>
        </span>
      </div>

      <button
        className={`${cell} ${st ? 'cursor-pointer hover:bg-panel' : 'cursor-not-allowed opacity-40'}`}
        onClick={() => st && setLog(!st.log)}
        title={st?.log ? `logs/${st.log}` : 'CSV flight log (written by the bridge)'}
      >
        <i className={`inline-block h-2 w-2 rounded-full ${st?.log ? 'blink bg-kill' : 'border border-mute'}`} />
        <span className="text-[12px] tracking-[0.14em]">REC</span>
        {st?.log && <span className="num text-[11px] text-mute">{st.rows}</span>}
      </button>
      <button
        className={`${cell} cursor-pointer hover:bg-panel ${S.legend ? '!bg-fg text-bg' : ''}`}
        onClick={() => {
          S.legend = !S.legend;
          bump();
        }}
        aria-label="Control map"
      >
        <span className="text-[12px] tracking-[0.14em]">MAP</span>
        <span className="key">H</span>
      </button>
      <button className={`${cell} cursor-pointer hover:bg-panel ${settings ? '!bg-fg text-bg' : ''}`} onClick={onSettings} aria-label="Settings">
        <span className="text-[12px] tracking-[0.14em]">TUNE</span>
      </button>
    </header>
  );
}
