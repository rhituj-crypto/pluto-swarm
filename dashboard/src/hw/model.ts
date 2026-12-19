/**
 * Hardware telemetry (live or recorded) as a TelemetryModel for the shared arena / charts / readout / timeline.
 * Drones are drawn at their ESTIMATE (there is no ground truth on hardware); the ring is the commanded target.
 * Every comparison is time-aligned: the command is interpolated at each estimate stamp (sim/analysis.errorSeries),
 * only between samples at most ALIGN_MAX_GAP_S apart. Missing or stale samples stay gaps; nothing is filled in.
 */
import type { DataSourceInfo, MissionEvent, Vec3 } from '../data/types';
import { ALIGN_MAX_GAP_S, errorSeries, fitCircle, posAt, valueAt, type ErrorSeries } from '../sim/analysis';
import type { Series } from '../sim/store';
import type { Band, PlotSpec, ReadoutRow, RibbonShape, SeriesLine, TelemetryModel, TimelinePhase } from '../telemetry/model';
import { lastAtOrBefore, niceMax, range } from '../telemetry/scale';
import type { Liftoff } from './protocol';
import type { HwStore } from './store';

const RING_POINTS = 181;
/** Line breaks where samples are further apart than this [s] (live ~25 Hz, recordings 5 Hz). */
const GAP_S = 0.6;
/** A sample older than this at the cursor counts as stale in the readout [s]. */
export const FRESH_S = 1.0;
const SEP_STEP_S = 0.2;

export interface HwModelOptions {
  source: DataSourceInfo;
  timeLabel: string;
  arena: { halfXM: number; halfYM: number };
  geofence?: { halfXM: number; halfYM: number };
  task: string | null;
  /** 'one' = only the selected drone is drawn in the arena and charts (colours stay those of the fleet). */
  focus: 'fleet' | 'one';
  selectedId: string;
  /** Streamed data: the drone keeps its last estimate this long after the newest sample [s]. */
  holdS: number;
  dryRun: boolean | null;
  /** Absolute (system) times; converted with store.rel. */
  liftoff: Record<string, Liftoff>;
  atAltitude: number | null;
  /** Marker and physical name per run id for the readout ('?' = not recorded). */
  identity: Record<string, { marker: string; physical: string; certain: boolean }>;
  /** Extra readout rows (live status from the stack). */
  extraRows?: (id: string, t: number) => ReadoutRow[];
}

export interface Separation {
  d: number;
  a: string;
  b: string;
  t: number;
  instants: number;
}

const f = (v: number | null | undefined, d = 2) => (v === null || v === undefined || !Number.isFinite(v) ? '—' : v.toFixed(d));

function intervals(s: Series, pred: (i: number) => boolean, end: number): [number, number][] {
  const out: [number, number][] = [];
  let open: number | null = null;
  for (let i = 0; i < s.n; i++) {
    const on = pred(i);
    if (on && open === null) open = s.t[i]!;
    else if (!on && open !== null) {
      out.push([open, s.t[i]!]);
      open = null;
    }
  }
  if (open !== null) out.push([open, Math.max(open + 0.05, end)]);
  return out;
}

/** Closest estimated separation over the run, only at instants where both drones have a FRESH estimate
 *  (interpolated between samples <= ALIGN_MAX_GAP_S apart). null with fewer than two such drones. */
export function closestSeparation(store: HwStore, ids: string[]): Separation | null {
  let best: Separation | null = null;
  let instants = 0;
  for (let t = 0; t <= store.latest + 1e-9; t += SEP_STEP_S) {
    const ps: [string, Vec3][] = [];
    for (const id of ids) {
      const p = posAt(store.drones[id]!.est, t, ALIGN_MAX_GAP_S, 0);
      if (p) ps.push([id, p]);
    }
    if (ps.length < 2) continue;
    instants++;
    for (let i = 0; i < ps.length; i++) {
      for (let j = i + 1; j < ps.length; j++) {
        const [a, pa] = ps[i]!;
        const [b, pb] = ps[j]!;
        const d = Math.hypot(pa.x - pb.x, pa.y - pb.y, pa.z - pb.z);
        if (!best || d < best.d) best = { d, a, b, t, instants: 0 };
      }
    }
  }
  return best ? { ...best, instants } : null;
}

function phasesFrom(events: MissionEvent[], end: number): TimelinePhase[] {
  const out: TimelinePhase[] = [];
  for (const e of events) {
    if (e.code !== 'PHASE') continue;
    const p = e.phase ?? e.message.replace(/^Phase /, '');
    const last = out[out.length - 1];
    if (last && last.phase === p) continue;
    if (last) last.t1 = e.t;
    out.push({ t0: e.t, t1: end, phase: p });
  }
  if (out.length) out[out.length - 1]!.t1 = Math.max(out[out.length - 1]!.t0, end);
  return out;
}

function ribbonThrough(pts: { i: number; p: Vec3 }[], task: string | null, t: number, level: number): RibbonShape | null {
  if (pts.length < 2 || task === 'hover') return null;
  if (task?.includes('circle') && pts.length >= 3) {
    const fit = fitCircle(pts.map((q) => q.p));
    if (fit && fit.r > 0.2 && fit.r < 6) {
      const order = pts
        .map((q) => ({ i: q.i, a: (Math.atan2(q.p.y - fit.cy, q.p.x - fit.cx) + 2 * Math.PI) % (2 * Math.PI), z: q.p.z }))
        .sort((a, b) => a.a - b.a);
      const points: Vec3[] = [];
      const blend: [number, number, number][] = [];
      for (let k = 0; k < RING_POINTS; k++) {
        const th = (k / (RING_POINTS - 1)) * 2 * Math.PI;
        let j = order.length - 1;
        for (let m = 0; m < order.length; m++) if (order[m]!.a <= th) j = m;
        const a = order[j]!;
        const b = order[(j + 1) % order.length]!;
        const a0 = a.a > th ? a.a - 2 * Math.PI : a.a;
        let b0 = b.a;
        while (b0 <= a0) b0 += 2 * Math.PI;
        const w = Math.min(1, Math.max(0, (th - a0) / (b0 - a0)));
        const z = a.z + (b.z - a.z) * (0.5 - 0.5 * Math.cos(Math.PI * w));
        points.push({ x: fit.cx + fit.r * Math.cos(th), y: fit.cy + fit.r * Math.sin(th), z });
        blend.push([a.i, b.i, w]);
      }
      return { points, slot: [], blend, closed: true, level, twistPhase: t * 0.5 };
    }
  }
  const xs = pts.map((q) => q.p.x);
  const ys = pts.map((q) => q.p.y);
  const alongX = Math.max(...xs) - Math.min(...xs) >= Math.max(...ys) - Math.min(...ys);
  const sorted = [...pts].sort((a, b) => (alongX ? a.p.x - b.p.x : a.p.y - b.p.y));
  const points: Vec3[] = [];
  const blend: [number, number, number][] = [];
  const per = Math.max(2, Math.floor((RING_POINTS - 1) / (sorted.length - 1)));
  for (let k = 0; k < sorted.length - 1; k++) {
    const a = sorted[k]!;
    const b = sorted[k + 1]!;
    for (let s = 0; s < per; s++) {
      const w = s / per;
      points.push({ x: a.p.x + (b.p.x - a.p.x) * w, y: a.p.y + (b.p.y - a.p.y) * w, z: a.p.z + (b.p.z - a.p.z) * w });
      blend.push([a.i, b.i, w]);
    }
  }
  const last = sorted[sorted.length - 1]!;
  points.push(last.p);
  blend.push([last.i, last.i, 0]);
  return { points, slot: [], blend, closed: false, level, twistPhase: t * 0.5 };
}

export interface HwDerived {
  tracking: Record<string, ErrorSeries>; // estimate vs command, at estimate stamps
  separation: Separation | null;
}

export function deriveHw(store: HwStore): HwDerived {
  const ids = store.droneIds;
  const tracking: Record<string, ErrorSeries> = {};
  for (const id of ids) tracking[id] = errorSeries(store.drones[id]!.est, store.drones[id]!.cmd);
  return { tracking, separation: closestSeparation(store, ids) };
}

export function modelFromHw(store: HwStore, derived: HwDerived, o: HwModelOptions): TelemetryModel {
  const ids = store.droneIds.length ? store.droneIds : ['D1'];
  const D = (id: string) => store.drones[id]!;
  const hasCmd = store.hasCommand();
  const show = (id: string) => o.focus === 'fleet' || id === o.selectedId;
  const one = o.focus === 'one';
  const tEnd = Math.max(10, store.latest);
  const estAt = (id: string, t: number) => posAt(D(id).est, t, ALIGN_MAX_GAP_S, o.holdS);
  const cmdAt = (id: string, t: number) => posAt(D(id).cmd, t, ALIGN_MAX_GAP_S, o.holdS);
  const telAt = (id: string, k: number, t: number) => {
    const s = D(id).tel;
    const i = lastAtOrBefore(s.t, s.n, t);
    if (i < 0 || t - s.t[i]! > FRESH_S + o.holdS) return null;
    const v = s.cols[k]![i]!;
    return Number.isFinite(v) ? v : null;
  };
  const statusAt = (id: string, t: number) => {
    const h = D(id).health;
    const i = lastAtOrBefore(h.t, h.n, t);
    if (i < 0 || t - h.t[i]! > FRESH_S + o.holdS) return null;
    return D(id).healthStatus[h.cols[3]![i]!] ?? '?';
  };
  const lastAge = (s: Series, t: number) => {
    const i = lastAtOrBefore(s.t, s.n, t);
    return i < 0 ? null : t - s.t[i]!;
  };
  const sel = (line: SeriesLine): SeriesLine => (one ? { ...line, selectedOnly: true } : line);
  const vAt = (fn: (id: string, t: number) => number | null) => (id: string, t: number) => (show(id) ? fn(id, t) : null);

  // ---- altitude: estimate solid, command dashed
  let zMax = 1.2;
  for (const id of ids) for (const s of [D(id).est, D(id).cmd]) for (const z of s.view(2)) if (z > zMax) zMax = z;
  const altMax = niceMax(zMax * 1.05, [1.2, 1.4, 1.6, 2.0, 2.4, 3.0]);
  const altLines: SeriesLine[] = ids.flatMap((id) => [
    ...(hasCmd ? [sel({ droneId: id, t: D(id).cmd.times(), v: D(id).cmd.view(2), style: 'dashed', maxGapS: GAP_S })] : []),
    sel({ droneId: id, t: D(id).est.times(), v: D(id).est.view(2), style: 'solid', maxGapS: GAP_S }),
  ]);
  const notTracking: Band[] = ids.filter(show).flatMap((id) =>
    intervals(D(id).health, (i) => D(id).healthStatus[D(id).health.cols[3]![i]!] !== 'TRACKING', store.latest).map(([t0, t1]) => ({
      t0, t1, droneId: id, kind: 'warning' as const, label: 'Estimator not TRACKING',
    })),
  );

  // ---- XY tracking error (estimate vs command, time-aligned)
  let xyTop = 0.05;
  for (const id of ids) for (const v of derived.tracking[id]?.xy ?? []) if (Number.isFinite(v) && v > xyTop) xyTop = v;
  const xyMax = niceMax(xyTop * 1.1, [0.05, 0.1, 0.15, 0.2, 0.3, 0.5, 1.0, 2.0]);
  const xyAt = (id: string, t: number) => {
    const e = posAt(D(id).est, t, ALIGN_MAX_GAP_S, o.holdS);
    const c = posAt(D(id).cmd, t, ALIGN_MAX_GAP_S, o.holdS);
    return e && c ? Math.hypot(e.x - c.x, e.y - c.y) : null;
  };

  // ---- battery, throttle, rtt
  const series = (k: number) => (id: string) => ({ t: D(id).tel.times(), v: D(id).tel.view(k) });
  const span = (k: number, lo: number, hi: number): [number, number] => {
    let a = Infinity;
    let b = -Infinity;
    for (const id of ids) for (const v of D(id).tel.view(k)) if (Number.isFinite(v)) {
      a = Math.min(a, v);
      b = Math.max(b, v);
    }
    return Number.isFinite(a) ? [Math.min(lo, a), Math.max(hi, b)] : [lo, hi];
  };
  const [vLo, vHi] = span(0, 3.5, 4.25);
  const vMin = Math.floor(vLo * 10) / 10;
  const vMax = Math.ceil(vHi * 10) / 10;
  const thrRecorded = ids.some((id) => D(id).tel.view(2).some(Number.isFinite));
  const [tLo, tHi] = span(2, 1000, 2000);
  let rttTop = 20;
  for (const id of ids) for (const v of D(id).tel.view(3)) if (Number.isFinite(v)) rttTop = Math.max(rttTop, v);
  const rttMax = niceMax(rttTop * 1.1, [20, 50, 100, 150, 200, 300, 500, 1000]);
  const linkBad: Band[] = ids.filter(show).flatMap((id) =>
    intervals(D(id).tel, (i) => D(id).tel.cols[4]![i] === 0, store.latest).map(([t0, t1]) => ({
      t0, t1, droneId: id, kind: 'warning' as const, label: 'Link not OK (no reply)',
    })),
  );

  const plots: PlotSpec[] = [
    {
      key: 'alt',
      title: 'Altitude',
      unit: 'm',
      note: hasCmd ? 'estimate · command' : 'estimate (no command recorded)',
      weight: 2,
      domain: [0, altMax],
      ticks: range(altMax, altMax > 1.6 ? 0.4 : 0.2),
      tickFormat: (v) => v.toFixed(1),
      digits: 2,
      lines: altLines,
      valueAt: vAt((id, t) => estAt(id, t)?.z ?? null),
      tooltipAt: (t) =>
        ids.filter(show).map((id) => ({
          key: id, label: id, droneId: id,
          value: `est ${f(estAt(id, t)?.z)}${hasCmd ? ` · cmd ${f(cmdAt(id, t)?.z)}` : ''} m · ${statusAt(id, t) ?? 'no status'}`,
        })),
      bands: notTracking,
      directLabels: true,
    },
    {
      key: 'xy',
      title: 'XY tracking error',
      unit: 'm',
      note: hasCmd ? 'estimate vs command' : 'unavailable: no command recorded',
      weight: 1,
      domain: [0, xyMax],
      ticks: range(xyMax, xyMax / 2),
      tickFormat: (v) => v.toFixed(2),
      digits: 3,
      lines: hasCmd ? ids.map((id) => sel({ droneId: id, t: derived.tracking[id]!.t, v: derived.tracking[id]!.xy, style: 'solid', maxGapS: GAP_S })) : [],
      valueAt: vAt(xyAt),
    },
    {
      key: 'batt',
      title: 'Battery',
      unit: 'V/cell',
      note: 'telemetry',
      weight: 1,
      domain: [vMin, vMax],
      ticks: [vMin, +((vMin + vMax) / 2).toFixed(2), vMax],
      tickFormat: (v) => v.toFixed(2),
      digits: 2,
      lines: ids.map((id) => sel({ droneId: id, ...series(0)(id), style: 'solid', maxGapS: 1.5 })),
      valueAt: vAt((id, t) => telAt(id, 0, t)),
    },
    {
      key: 'thr',
      title: 'Throttle sent',
      unit: 'RC',
      note: thrRecorded ? 'rc_sent[2]' : o.dryRun ? 'dry run: nothing sent' : 'not recorded',
      weight: 1,
      domain: [Math.floor(tLo / 100) * 100, Math.ceil(tHi / 100) * 100],
      ticks: [Math.floor(tLo / 100) * 100, Math.ceil(tHi / 100) * 100],
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: thrRecorded ? ids.map((id) => sel({ droneId: id, ...series(2)(id), style: 'solid', maxGapS: 1.5 })) : [],
      valueAt: vAt((id, t) => telAt(id, 2, t)),
    },
    {
      key: 'rtt',
      title: 'Link RTT',
      unit: 'ms',
      note: 'MSP round trip',
      weight: 1,
      domain: [0, rttMax],
      ticks: [0, rttMax / 2, rttMax],
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: ids.map((id) => sel({ droneId: id, ...series(3)(id), style: 'solid', maxGapS: 1.5 })),
      valueAt: vAt((id, t) => telAt(id, 3, t)),
      bands: linkBad,
    },
  ];

  const events: MissionEvent[] = store.events
    .filter((e) => !one || !e.droneId || e.droneId === o.selectedId)
    .map((e) => ({ ...e, severity: e.severity, phase: e.code === 'PHASE' ? e.message.replace(/^Phase /, '') : e.phase }));
  const phases = phasesFrom(events, store.latest);
  const phaseAt = (t: number) => {
    let p = store.samples ? 'STARTING' : 'WAITING';
    for (const ph of phases) if (ph.t0 <= t) p = ph.phase;
    return p;
  };
  const rel = (t: number | null | undefined) => (t === null || t === undefined ? null : store.rel(t));
  const sep = derived.separation;

  return {
    version: store.version,
    source: o.source,
    droneIds: ids,
    tStart: 0,
    tEnd,
    timeLabel: o.timeLabel,
    chartLeftPx: 150,
    plots,
    legend: [
      { style: 'solid', label: 'Estimate' },
      ...(hasCmd ? [{ style: 'dashed' as const, label: 'Command' }] : []),
      { style: 'band', label: 'Not tracking / link not OK' },
    ],
    events,
    phases,
    phaseMarks: phases.slice(1).map((p) => ({ t: p.t0, label: p.phase.replace('_', ' ') })),
    arena: { arena: o.arena, geofence: o.geofence, floorPath: null },
    phaseAt,
    bodyAt: (id, t) => (show(id) ? estAt(id, t) : null),
    ghostAt: (id, t) => (show(id) ? cmdAt(id, t) : null),
    ribbonAt: (t) => {
      if (one || !hasCmd) return null;
      const pts: { i: number; p: Vec3 }[] = [];
      ids.forEach((id, i) => {
        const p = cmdAt(id, t);
        if (p) pts.push({ i, p });
      });
      const ph = phaseAt(t);
      return ribbonThrough(pts, o.task, t, ph === 'WAVE' ? 1 : ph === 'LAND' || ph === 'DONE' ? 0.25 : 0.55);
    },
    readout: (id, t): ReadoutRow[] => {
      const e = estAt(id, t);
      const c = cmdAt(id, t);
      const idn = o.identity[id];
      const st = statusAt(id, t);
      const age = valueAt(D(id).health, 0, t, 1.0);
      const v = telAt(id, 0, t);
      const thr = telAt(id, 2, t);
      const rtt = telAt(id, 3, t);
      const ok = telAt(id, 4, t);
      const armed = telAt(id, 5, t);
      const fw = telAt(id, 6, t);
      const estAge = lastAge(D(id).est, t);
      const telAge = lastAge(D(id).tel, t);
      const lo = o.liftoff[id];
      const loT = rel(lo?.t);
      const altT = rel(o.atAltitude);
      let lift = 'not reported per drone';
      let liftWarn: string | undefined;
      if (lo && loT !== null && loT <= t) {
        lift = lo.kind === 'SLOW_LIFTOFF' ? 'detected, late (SLOW_LIFTOFF)' : 'identity mismatch';
        liftWarn = lo.detail;
      } else if (altT !== null && altT <= t) lift = 'swarm at altitude (ALTITUDE_REACHED)';
      let armedText = '—';
      let armedWarn: string | undefined;
      if (o.dryRun) armedText = armed === 1 ? 'pretend (dry run, not armed)' : armed === 0 ? 'no (dry run)' : '—';
      else if (fw === 1) armedText = 'yes (confirmed by the drone)';
      else if (armed === 1) {
        armedText = 'commanded, not confirmed';
        armedWarn = 'The bridge commands arming but the flight controller does not report ARMED';
      } else if (armed === 0) armedText = 'no';
      const rows: ReadoutRow[] = [
        { label: 'Identity', value: idn ? `marker ${idn.marker} · ${idn.physical}` : '—', unit: '', warn: idn && !idn.certain ? 'Mapping not recorded with certainty' : undefined, testId: 'ro-identity' },
        { label: 'Altitude (est)', value: f(e?.z), unit: 'm', testId: 'ro-est-z', warn: estAge !== null && estAge > FRESH_S + o.holdS ? `No estimate for ${estAge.toFixed(1)} s` : undefined },
        { label: 'Altitude (cmd)', value: hasCmd ? f(c?.z) : 'not recorded', unit: hasCmd ? 'm' : '', testId: 'ro-cmd-z' },
        { label: 'XY error (est−cmd)', value: e && c ? Math.hypot(e.x - c.x, e.y - c.y).toFixed(3) : '—', unit: 'm', testId: 'ro-track' },
        { label: 'Tracking', value: st ?? 'no status', unit: '', warn: st && st !== 'TRACKING' ? `Estimator ${st}` : st === null ? 'No fresh estimator health' : undefined, testId: 'ro-status' },
        { label: 'Camera XY age', value: f(age, 0), unit: 'ms', testId: 'ro-age' },
        { label: 'Battery', value: f(v), unit: 'V/cell', testId: 'ro-batt', warn: telAge !== null && telAge > FRESH_S + o.holdS ? `No telemetry for ${telAge.toFixed(1)} s` : undefined },
        { label: 'Throttle sent', value: thr === null ? (o.dryRun ? 'none (dry run)' : '—') : thr.toFixed(0), unit: thr === null ? '' : 'RC', testId: 'ro-thr' },
        { label: 'Link RTT', value: f(rtt, 0), unit: 'ms', testId: 'ro-rtt' },
        { label: 'Link', value: ok === null ? '—' : ok ? 'OK' : 'NOT OK', unit: '', warn: ok === 0 ? 'No reply within link_ok_timeout_s' : undefined, testId: 'ro-link' },
        { label: 'Armed', value: armedText, unit: '', warn: armedWarn, testId: 'ro-armed' },
        { label: 'Lift-off', value: lift, unit: '', warn: liftWarn, testId: 'ro-liftoff' },
        { label: 'Closest separation', value: sep ? `${sep.d.toFixed(2)} m ${sep.a}–${sep.b}` : 'needs 2 fresh estimates', unit: '', testId: 'ro-sep' },
        ...(o.extraRows ? o.extraRows(id, t) : []),
      ];
      return rows;
    },
  };
}
