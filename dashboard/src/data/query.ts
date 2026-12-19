import type {
  CircleFormation,
  DroneSample,
  FormationSample,
  MissionEvent,
  MissionPhase,
  MissionRecording,
  Vec3,
} from './types';

/** Horizontal distance between estimated and commanded position [m]. */
export function xyError(s: Pick<DroneSample, 'cmd' | 'est'>): number {
  return Math.hypot(s.est.x - s.cmd.x, s.est.y - s.cmd.y);
}

/** Index of the last sample with sample.t <= t (0 if t is before the first). */
export function indexAtOrBefore<T extends { t: number }>(series: readonly T[], t: number): number {
  let lo = 0;
  let hi = series.length - 1;
  if (hi < 0 || t <= series[0]!.t) return 0;
  if (t >= series[hi]!.t) return hi;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (series[mid]!.t <= t) lo = mid;
    else hi = mid;
  }
  return lo;
}

const lerp = (a: number, b: number, f: number) => a + (b - a) * f;
const lerpVec = (a: Vec3, b: Vec3, f: number): Vec3 => ({
  x: lerp(a.x, b.x, f),
  y: lerp(a.y, b.y, f),
  z: lerp(a.z, b.z, f),
});

/** Drone sample at time t, linearly interpolated between neighbouring samples. */
export function droneSampleAt(series: readonly DroneSample[], t: number): DroneSample {
  const i = indexAtOrBefore(series, t);
  const a = series[i]!;
  const b = series[Math.min(i + 1, series.length - 1)]!;
  const span = b.t - a.t;
  const f = span > 0 ? Math.min(1, Math.max(0, (t - a.t) / span)) : 0;
  return {
    t,
    cmd: lerpVec(a.cmd, b.cmd, f),
    est: lerpVec(a.est, b.est, f),
    linkRttMs: lerp(a.linkRttMs, b.linkRttMs, f),
    obsAgeMs: lerp(a.obsAgeMs, b.obsAgeMs, f),
  };
}

export function formationAt(series: readonly FormationSample[], t: number): FormationSample {
  const i = indexAtOrBefore(series, t);
  const a = series[i]!;
  const b = series[Math.min(i + 1, series.length - 1)]!;
  const span = b.t - a.t;
  const f = span > 0 ? Math.min(1, Math.max(0, (t - a.t) / span)) : 0;
  return {
    t,
    rotationRad: lerp(a.rotationRad, b.rotationRad, f),
    amplitudeM: lerp(a.amplitudeM, b.amplitudeM, f),
    wavePhaseRad: lerp(a.wavePhaseRad, b.wavePhaseRad, f),
  };
}

/** Slot angle of drone `index` on the ring for a given rotation [rad]. */
export function slotAngle(f: CircleFormation, index: number, n: number, rotationRad: number): number {
  return f.slotAngle0Rad + f.slotDirection * (index * 2 * Math.PI) / n + rotationRad;
}

/**
 * Planned wave height at ring angle `angle`. Matches the commanded height of every drone
 * at its own slot angle, so the ribbon passes through the commanded positions.
 */
export function plannedHeightAt(
  f: CircleFormation,
  state: FormationSample,
  angle: number,
): number {
  // Continuous slot index of this angle (drone k sits at k).
  const along = (f.slotDirection * (angle - f.slotAngle0Rad - state.rotationRad)) / (2 * Math.PI);
  return f.hoverHeightM + state.amplitudeM * Math.sin(state.wavePhaseRad - f.wavelengths * 2 * Math.PI * along);
}

/** Continuous drone index (0..n) at ring angle, used to blend ribbon colours. */
export function slotPositionAt(f: CircleFormation, n: number, rotationRad: number, angle: number): number {
  const along = (f.slotDirection * (angle - f.slotAngle0Rad - rotationRad)) / (2 * Math.PI);
  const p = (along * n) % n;
  return p < 0 ? p + n : p;
}

/** Phase in effect at time t (from the last phase event at or before t). */
export function phaseAt(events: readonly MissionEvent[], t: number): MissionPhase {
  let phase: MissionPhase = 'PREFLIGHT';
  for (const e of events) {
    if (e.t > t) break;
    if (e.phase) phase = e.phase;
  }
  return phase;
}

/** Snapshot of every drone at time t: the single place panels read time-dependent values from. */
export function snapshotAt(rec: MissionRecording, t: number) {
  const drones: Record<string, DroneSample & { xyErrorM: number }> = {};
  for (const id of rec.meta.droneIds) {
    const s = droneSampleAt(rec.samples[id]!, t);
    drones[id] = { ...s, xyErrorM: xyError(s) };
  }
  return { t, phase: phaseAt(rec.events, t), drones };
}

export type Snapshot = ReturnType<typeof snapshotAt>;
