import { createContext, useContext, useSyncExternalStore } from 'react';
import type { PlaybackClock } from './clock';

export const ClockContext = createContext<PlaybackClock | null>(null);

export function useClock(): PlaybackClock {
  const c = useContext(ClockContext);
  if (!c) throw new Error('useClock outside ClockContext');
  return c;
}

/** Re-renders on every clock change (time, play state, rate). */
export function useClockState() {
  const clock = useClock();
  return useSyncExternalStore(clock.subscribe, clock.getState);
}
