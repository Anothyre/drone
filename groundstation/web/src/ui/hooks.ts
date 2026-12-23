import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { subscribe, version } from '../core/engine';

// One shared rAF loop. Hot visuals write straight to the DOM — React never re-renders at 60 fps.
const frameSubs = new Set<(t: number) => void>();
let running = false;
function loop(t: number) {
  frameSubs.forEach((f) => f(t));
  requestAnimationFrame(loop);
}

export function useFrame(fn: (t: number) => void) {
  const ref = useRef(fn);
  ref.current = fn;
  useEffect(() => {
    const f = (t: number) => ref.current(t);
    frameSubs.add(f);
    if (!running) {
      running = true;
      requestAnimationFrame(loop);
    }
    return () => {
      frameSubs.delete(f);
    };
  }, []);
}

/** Re-render on discrete engine changes (arm state, modes, connections…). */
export const useSnap = () => useSyncExternalStore(subscribe, version, version);

/** Low-rate re-render for slow readouts fed by the bridge status. */
export function useTicker(ms: number) {
  const [, set] = useState(0);
  useEffect(() => {
    const id = setInterval(() => set((n) => n + 1), ms);
    return () => clearInterval(id);
  }, [ms]);
}

export const pct = (v: number) => String(Math.round(v * 100)).padStart(2, '0');
export const sgn = (v: number) => (v < 0 ? '−' : '+') + Math.abs(v).toFixed(2);
