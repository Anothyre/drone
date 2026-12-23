import { useRef } from 'react';
import { S, armHold, cmd, kill, setThrMode } from '../core/engine';
import { link, liveTlm } from '../core/link';
import { useFrame, useSnap, useTicker } from './hooks';

function Pip({ ok, label, soft }: { ok: boolean; label: string; soft?: boolean }) {
  const bad = soft ? 'text-warn border-warn/50' : 'text-mute border-line group-data-[deny=true]:border-kill group-data-[deny=true]:bg-kill group-data-[deny=true]:text-bg';
  return (
    <div className={`flex items-center gap-2 border px-2 py-1.5 transition-colors ${ok ? 'border-line text-fg' : bad}`}>
      <i className={`h-1.5 w-1.5 ${ok ? 'bg-ok' : soft ? 'bg-warn' : 'bg-current'}`} />
      <span className="text-[11px] tracking-[0.14em]">{label}</span>
    </div>
  );
}

export function Rail() {
  useSnap();
  useTicker(200);
  const prog = useRef<HTMLDivElement>(null);
  const checks = useRef<HTMLDivElement>(null);
  const tlm = liveTlm();
  const fcImuOk = !!tlm && !!(tlm.flags & 1);
  const fcTiltDeg = tlm ? Math.round(Math.max(Math.abs(tlm.roll), Math.abs(tlm.pitch))) : 0;
  const fcLevelOk = !!tlm && Math.abs(tlm.roll) <= 15 && Math.abs(tlm.pitch) <= 15;
  useFrame(() => {
    if (prog.current) prog.current.style.transform = `scaleX(${S.armProg.toFixed(3)})`;
    if (checks.current) checks.current.dataset.deny = String(S.armDeny > 0 && performance.now() - S.armDeny < 350);
  });

  const arm = S.arm;
  const armed = arm === 'ARMED';
  const killed = arm === 'KILLED';
  const direct = S.thrMode === 'DIRECT';
  const cmdBtn = `flex flex-1 items-center justify-between gap-3 border px-3 py-2 text-[13px] tracking-[0.14em] transition-colors ${
    armed ? 'cursor-pointer border-fg/60 text-fg hover:bg-fg hover:text-bg' : 'cursor-not-allowed border-line text-mute'
  }`;

  return (
    <div className="grid grid-cols-2 gap-px border-t border-line bg-line xl:grid-cols-[minmax(260px,1.25fr)_auto_1fr_1fr_minmax(150px,0.8fr)_minmax(200px,1fr)]">
      {/* ARM — deliberate hold, needs throttle 0 + centred sticks */}
      <button
        onPointerDown={(e) => {
          e.currentTarget.setPointerCapture(e.pointerId);
          armHold(true);
        }}
        onPointerUp={() => armHold(false)}
        onPointerCancel={() => armHold(false)}
        onLostPointerCapture={() => armHold(false)}
        onContextMenu={(e) => e.preventDefault()}
        className={`relative col-span-2 cursor-pointer touch-none overflow-hidden px-4 py-3 text-left transition-colors xl:col-span-1 ${
          armed ? 'bg-hot text-bg' : killed ? 'hazard bg-bg text-kill' : 'bg-bg text-fg hover:bg-panel'
        }`}
      >
        <div className="flex items-center justify-between">
          <span className="text-[10px] tracking-[0.16em] opacity-60">STATE</span>
          <span className="text-[10px] tracking-[0.16em] opacity-60">HOLD → {armed ? 'DISARM' : killed ? 'RESET LATCH' : 'ARM'}</span>
        </div>
        <div className="mt-1 text-[40px] leading-none tracking-[0.2em]">{arm}</div>
        {killed && S.killReason && (
          <div className="mt-1 text-[10px] font-semibold tracking-[0.12em] text-kill">{S.killReason}</div>
        )}
        <div className="mt-2 flex items-center gap-1 text-[10px] opacity-80">
          <span className="key">LB</span>+<span className="key">RB</span>
          <span className="mx-1 opacity-50">/</span>
          <span className="key">R</span>
          <span className="mx-1 opacity-50">/</span>
          <span className="tracking-[0.16em]">PRESS HERE</span>
        </div>
        <div ref={prog} className="absolute inset-x-0 bottom-0 h-1.5 origin-left" style={{ background: armed ? 'var(--color-bg)' : 'var(--color-ok)', transform: 'scaleX(0)' }} />
      </button>

      {/* preflight */}
      <div ref={checks} data-deny="false" className="group flex flex-row flex-wrap content-center gap-1.5 bg-bg p-3 xl:flex-col">
        <Pip ok={S.chk.thr} label="THR 0" />
        <Pip ok={S.chk.ctr} label="CENTRED" />
        <Pip ok={link.up} label={link.up ? 'UPLINK' : 'NO UPLINK'} soft />
        {tlm && (
          <>
            <Pip ok={fcImuOk} label={fcImuOk ? 'FC IMU' : 'NO IMU'} />
            <Pip ok={fcLevelOk} label={fcLevelOk ? 'LEVEL' : `TILT ${fcTiltDeg}°`} />
          </>
        )}
      </div>

      {/* throttle model */}
      <div className="bg-bg p-3">
        <div className="mb-2 flex items-center justify-between">
          <span className="lbl">THROTTLE MODEL</span>
          {S.pickup ? (
            <span className="lbl blink !text-warn">MATCH RT TO TAKE OVER</span>
          ) : S.autoHold ? (
            <span className="lbl !text-warn">AUTO · PAD LOSS</span>
          ) : (
            <span className="flex gap-1">
              <span className="key">◄►</span>
              <span className="key">M</span>
            </span>
          )}
        </div>
        <div className="seg">
          <button data-on={direct} onClick={() => setThrMode('DIRECT')}>
            DIRECT
          </button>
          <button data-on={!direct} onClick={() => setThrMode('HOLD')}>
            HOLD
          </button>
        </div>
        <div className="lbl mt-2">{direct ? 'RT SPRING · RELEASE = 0' : 'L-STICK ↕ RATE · RELEASE = HOLD'}</div>
      </div>

      {/* flight mode command */}
      <div className="bg-bg p-3">
        <div className="mb-2 flex items-center justify-between">
          <span className="lbl">FLIGHT MODE CMD</span>
          <span className="flex gap-1">
            <span className="key">Y</span>
            <span className="key">1</span>
            <span className="key">2</span>
          </span>
        </div>
        <div className="seg">
          <button data-on={S.fltMode === 'STAB'} onClick={() => cmd('STAB')}>
            STAB
          </button>
          <button data-on={S.fltMode === 'ALT'} onClick={() => cmd('ALT')}>
            ALT HOLD
          </button>
        </div>
        <div className="lbl mt-2">LAST SENT · UNCONFIRMED</div>
      </div>

      <div className="flex flex-col gap-1.5 bg-bg p-3">
        <button className={cmdBtn} onClick={() => cmd('TAKEOFF')} disabled={!armed}>
          TAKEOFF
          <span className="flex gap-1">
            <span className="key">A</span>
            <span className="key">T</span>
          </span>
        </button>
        <button className={cmdBtn} onClick={() => cmd('LAND')} disabled={!armed}>
          LAND
          <span className="flex gap-1">
            <span className="key">X</span>
            <span className="key">L</span>
          </span>
        </button>
      </div>

      {/* KILL — one press, fires on pointer-down */}
      <button
        onPointerDown={() => kill('SCREEN')}
        className="relative col-span-2 flex cursor-pointer touch-none items-center justify-center gap-4 overflow-hidden bg-kill px-8 py-4 text-bg transition-[filter] hover:brightness-110 active:brightness-75 xl:col-span-1"
        aria-label="Kill motors"
      >
        <span className="hazard-solid absolute inset-y-0 left-0 w-3" />
        <span className="hazard-solid absolute inset-y-0 right-0 w-3" />
        <span className="text-[40px] leading-none tracking-[0.26em]">KILL</span>
        <span className="flex flex-col gap-1">
          <span className="key">B</span>
          <span className="key">SPACE</span>
        </span>
      </button>
    </div>
  );
}
