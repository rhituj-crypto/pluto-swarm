/**
 * Simulation tab: the buffered ROS run as a TelemetryModel for the shared arena / charts / readout.
 * Ground truth, estimate and command stay separate streams; errors are computed at ROS stamps.
 */
import type { DataSourceInfo, MissionEvent, Vec3 } from '../data/types';
import type { Band, PlotSpec, ReadoutRow, RibbonShape, SeriesLine, TelemetryModel, TimelinePhase } from '../telemetry/model';
import { lastAtOrBefore, niceMax, range } from '../telemetry/scale';
import { errorSeries, fitCircle, posAt, ringHeight, stepAt, valueAt, type ErrorSeries } from './analysis';
import type { AdapterInfo, RunInfo } from './protocol';
import type { RunStore, Series, TimedRow } from './store';

/** Drone model keeps its last truth position this long after the newest sample (then hidden). */
const HOLD_S = 1e9;
const CMD_HOLD_S = 1.0;
/** /clock can run a little ahead of the newest truth stamp: readout and cursor keep the last truth this long. */
const LIVE_HOLD_S = 0.5;
const RING_POINTS = 241;

export function sourceInfo(adapter: AdapterInfo | null): DataSourceInfo {
  if (adapter?.feed === 'test') {
    return {
      kind: 'test',
      label: 'Test feed (synthetic, no ROS)',
      detail: 'The adapter runs with --test-feed: synthetic ROS-shaped messages and a stand-in launch process. Not simulator output.',
      live: true,
    };
  }
  return {
    kind: 'ros',
    label: 'ROS Simulation',
    detail: adapter
      ? `ROS 2 topics of the simulator on ROS_DOMAIN_ID ${adapter.domainId}${adapter.localhostOnly ? ' (localhost only)' : ''}, via the dashboard adapter.`
      : 'ROS 2 topics of the simulator via the dashboard adapter.',
    live: true,
  };
}

function rowAt<T>(rows: TimedRow<T>[], t: number): T | null {
  let lo = 0;
  let hi = rows.length - 1;
  if (hi < 0 || t < rows[0]!.t) return null;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (rows[mid]!.t <= t) lo = mid;
    else hi = mid - 1;
  }
  return rows[lo]!.v;
}

/** [t0, t1] intervals where pred(sample) holds (a step signal). */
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

function phaseTimeline(store: RunStore): TimelinePhase[] {
  const out: TimelinePhase[] = [];
  for (const r of store.mission) {
    const p = r.v.phase;
    if (!p) continue;
    const last = out[out.length - 1];
    if (last && last.phase === p) continue;
    if (last) last.t1 = r.t;
    out.push({ t0: r.t, t1: store.latest, phase: p });
  }
  if (out.length) out[out.length - 1]!.t1 = Math.max(out[out.length - 1]!.t0, store.latest);
  return out;
}

function taskAt(store: RunStore, run: RunInfo, t: number): string {
  const task = rowAt(store.mission, t)?.task ?? run.config.formation;
  if (task.includes('circle') && task.includes('line')) return run.config.formation;
  return task;
}

function ribbon(store: RunStore, run: RunInfo, t: number, phase: string): RibbonShape | null {
  const ids = store.droneIds;
  const task = taskAt(store, run, t);
  const pts: { i: number; p: Vec3 }[] = [];
  ids.forEach((id, i) => {
    const p = posAt(store.drones[id]!.cmd, t, 0.5, CMD_HOLD_S);
    if (p) pts.push({ i, p });
  });
  if (pts.length < 2 || task === 'hover') return null;
  const level = phase === 'WAVE' ? 1 : phase === 'LAND' || phase === 'DONE' ? 0.25 : 0.55;
  const eff = run.effective;

  if (task === 'circle') {
    const fit = fitCircle(pts.map((q) => q.p));
    const c = fit && fit.r > 0.2 && fit.r < 6 ? fit : { cx: eff.circle.centerXY[0], cy: eff.circle.centerXY[1], r: eff.circle.radiusM };
    const ang = pts.map((q) => Math.atan2(q.p.y - c.cy, q.p.x - c.cx));
    const zAt = ringHeight(ang, pts.map((q) => q.p.z), eff.wave.wavelengths || 1);
    // drones in angle order, for the colour blend between neighbours
    const order = pts.map((q, k) => ({ i: q.i, a: ((ang[k]! % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI) })).sort((a, b) => a.a - b.a);
    const points: Vec3[] = [];
    const blend: [number, number, number][] = [];
    for (let k = 0; k < RING_POINTS; k++) {
      const th = (k / (RING_POINTS - 1)) * 2 * Math.PI;
      points.push({ x: c.cx + c.r * Math.cos(th), y: c.cy + c.r * Math.sin(th), z: zAt(th) });
      let j = order.length - 1;
      for (let m = 0; m < order.length; m++) if (order[m]!.a <= th) j = m;
      const a = order[j]!;
      const b = order[(j + 1) % order.length]!;
      const a0 = a.a > th ? a.a - 2 * Math.PI : a.a;
      let b0 = b.a;
      while (b0 <= a0) b0 += 2 * Math.PI;
      const w = Math.min(1, Math.max(0, (th - a0) / (b0 - a0)));
      blend.push([a.i, b.i, w]);
    }
    return { points, slot: [], blend, closed: true, level, twistPhase: t * 0.5 };
  }

  // line (or anything else): through the commanded positions, ordered along the line
  const ux = eff.line.axis === 'x' ? 1 : 0;
  const uy = 1 - ux;
  const sorted = [...pts].sort((a, b) => a.p.x * ux + a.p.y * uy - (b.p.x * ux + b.p.y * uy));
  const points: Vec3[] = [];
  const blend: [number, number, number][] = [];
  const per = Math.floor((RING_POINTS - 1) / (sorted.length - 1));
  for (let k = 0; k < sorted.length - 1; k++) {
    const a = sorted[k]!;
    const b = sorted[k + 1]!;
    for (let s = 0; s < per; s++) {
      const f = s / per;
      points.push({ x: a.p.x + (b.p.x - a.p.x) * f, y: a.p.y + (b.p.y - a.p.y) * f, z: a.p.z + (b.p.z - a.p.z) * f });
      blend.push([a.i, b.i, f]);
    }
  }
  const z = sorted[sorted.length - 1]!;
  points.push(z.p);
  blend.push([z.i, z.i, 0]);
  return { points, slot: [], blend, closed: false, level, twistPhase: t * 0.5 };
}

function floorPath(store: RunStore, run: RunInfo): TelemetryModel['arena']['floorPath'] {
  const eff = run.effective;
  const ids = store.droneIds;
  const t = store.latest;
  const cmds = ids.map((id) => posAt(store.drones[id]!.cmd, t, 0.5, CMD_HOLD_S)).filter((p): p is Vec3 => !!p);
  const task = taskAt(store, run, t);
  if (task === 'circle' || (task !== 'line' && run.config.formation === 'circle')) {
    const fit = cmds.length >= 3 ? fitCircle(cmds) : null;
    const c = fit && fit.r > 0.2 && fit.r < 6 ? fit : { cx: eff.circle.centerXY[0], cy: eff.circle.centerXY[1], r: eff.circle.radiusM };
    const points: [number, number][] = [];
    for (let i = 0; i < 160; i++) {
      const a = (i / 160) * 2 * Math.PI;
      points.push([c.cx + c.r * Math.cos(a), c.cy + c.r * Math.sin(a)]);
    }
    return { points, closed: true };
  }
  if (task === 'line') {
    const [cx, cy] = eff.line.centerXY;
    const half = ((ids.length - 1) * eff.line.spacingM) / 2 + eff.line.spacingM / 2;
    return eff.line.axis === 'x'
      ? { points: [[cx - half, cy], [cx + half, cy]], closed: false }
      : { points: [[cx, cy - half], [cx, cy + half]], closed: false };
  }
  return null;
}

function xyz(s: Series): { t: Float64Array; x: Float64Array; y: Float64Array; z: Float64Array } {
  return { t: s.times(), x: s.view(0), y: s.view(1), z: s.view(2) };
}

export interface DerivedRun {
  tracking: Record<string, ErrorSeries>; // truth vs command, at truth stamps
  estimation: Record<string, ErrorSeries>; // estimate vs truth, at estimate stamps
}

export function derive(store: RunStore): DerivedRun {
  const tracking: Record<string, ErrorSeries> = {};
  const estimation: Record<string, ErrorSeries> = {};
  for (const id of store.droneIds) {
    const d = store.drones[id]!;
    tracking[id] = errorSeries(d.gt, d.cmd);
    estimation[id] = errorSeries(d.est, d.gt);
  }
  return { tracking, estimation };
}

const f2 = (v: number | null | undefined, d = 2) => (v === null || v === undefined || !Number.isFinite(v) ? '—' : v.toFixed(d));

export function modelFromLiveStore(store: RunStore, run: RunInfo, adapter: AdapterInfo | null, derived: DerivedRun): TelemetryModel {
  const ids = store.droneIds;
  const tEnd = Math.max(20, store.latest);
  const S = (id: string) => store.drones[id]!;
  const gtAt = (id: string, t: number) => posAt(S(id).gt, t, 0.5, LIVE_HOLD_S);
  const cmdAt = (id: string, t: number) => posAt(S(id).cmd, t, 0.5, LIVE_HOLD_S);
  const estAt = (id: string, t: number) => posAt(S(id).est, t, 0.5, LIVE_HOLD_S);

  // ---- altitude
  let zMax = 1.2;
  for (const id of ids) {
    for (const s of [S(id).gt, S(id).cmd]) {
      const z = s.view(2);
      for (let i = 0; i < z.length; i++) if (z[i]! > zMax) zMax = z[i]!;
    }
  }
  const altMax = niceMax(zMax * 1.05, [1.2, 1.4, 1.6, 2.0, 2.4, 3.0, 4.0]);
  const altLines: SeriesLine[] = ids.flatMap((id) => {
    const g = xyz(S(id).gt);
    const c = xyz(S(id).cmd);
    const e = xyz(S(id).est);
    return [
      { droneId: id, t: c.t, v: c.z, style: 'dashed' as const, maxGapS: 0.6 },
      { droneId: id, t: e.t, v: e.z, style: 'dotted' as const, selectedOnly: true, maxGapS: 0.6 },
      { droneId: id, t: g.t, v: g.z, style: 'solid' as const, maxGapS: 0.6 },
    ];
  });

  // ---- tracking error (truth vs command)
  let xyTop = 0.05;
  for (const id of ids) {
    const v = derived.tracking[id]!.xy;
    for (let i = 0; i < v.length; i++) if (v[i]! > xyTop && Number.isFinite(v[i]!)) xyTop = v[i]!;
  }
  const xyMax = niceMax(xyTop * 1.1, [0.05, 0.1, 0.15, 0.2, 0.3, 0.5, 1.0, 2.0]);
  const trackAt = (id: string, t: number) => {
    const g = gtAt(id, t);
    const c = cmdAt(id, t);
    return g && c ? Math.hypot(g.x - c.x, g.y - c.y) : null;
  };

  // ---- RC transport delay (one-way, all drones) from /swarm/plant_status
  const pt = new Float64Array(store.plant.length);
  const pmean = new Float64Array(store.plant.length);
  const pmax = new Float64Array(store.plant.length);
  let rcTop = 20;
  store.plant.forEach((r, i) => {
    pt[i] = r.t;
    pmean[i] = r.v.rcTransportMeanMs ?? NaN;
    pmax[i] = r.v.rcTransportMaxMs ?? NaN;
    if (Number.isFinite(pmax[i]!)) rcTop = Math.max(rcTop, pmax[i]!);
  });
  const rcMax = niceMax(rcTop * 1.1, [20, 50, 100, 200, 300, 500, 1000, 2000]);
  const linkBands: Band[] = ids.flatMap((id) =>
    intervals(S(id).link, (i) => S(id).link.cols[0]![i] === 0, store.latest).map(([t0, t1]) => ({
      t0, t1, droneId: id, kind: 'warning' as const, label: 'RC link not OK (no packet for 0.25 s)',
    })),
  );
  const linkOkAt = (id: string, t: number) => {
    const v = stepAt(S(id).link, 0, t);
    return v === null ? null : v === 1;
  };

  // ---- camera xy observation age, estimator status
  let ageTop = 100;
  for (const id of ids) {
    const v = S(id).health.view(0);
    for (let i = 0; i < v.length; i++) if (Number.isFinite(v[i]!)) ageTop = Math.max(ageTop, v[i]!);
  }
  const ageMax = niceMax(ageTop * 1.05, [100, 200, 400, 500, 750, 1000, 2000, 5000, 10000]);
  const statusAt = (id: string, t: number) => {
    const h = S(id).health;
    const i = lastAtOrBefore(h.t, h.n, t);
    return i < 0 ? null : S(id).healthStatus[h.cols[3]![i]!] ?? '?';
  };
  const estBands: Band[] = ids.flatMap((id) => {
    const h = S(id);
    return intervals(h.health, (i) => h.healthStatus[h.health.cols[3]![i]!] !== 'TRACKING', store.latest).map(([t0, t1]) => ({
      t0, t1, droneId: id, kind: 'warning' as const, label: 'Estimator not TRACKING',
    }));
  });

  const plots: PlotSpec[] = [
    {
      key: 'alt',
      title: 'Altitude',
      unit: 'm',
      note: 'truth · cmd · est',
      weight: 2.2,
      domain: [0, altMax],
      ticks: range(altMax, altMax > 1.6 ? 0.4 : 0.2),
      tickFormat: (v) => v.toFixed(1),
      digits: 2,
      lines: altLines,
      valueAt: (id, t) => gtAt(id, t)?.z ?? null,
      tooltipAt: (t) =>
        ids.map((id) => ({
          key: id,
          label: id,
          droneId: id,
          value: `${f2(gtAt(id, t)?.z)} · cmd ${f2(cmdAt(id, t)?.z)} · est ${f2(estAt(id, t)?.z)} m`,
        })),
      directLabels: true,
    },
    {
      key: 'xy',
      title: 'XY tracking error',
      unit: 'm',
      note: 'truth vs command',
      weight: 1,
      domain: [0, xyMax],
      ticks: range(xyMax, xyMax / 2),
      tickFormat: (v) => v.toFixed(2),
      digits: 3,
      lines: ids.map((id) => ({ droneId: id, t: derived.tracking[id]!.t, v: derived.tracking[id]!.xy, style: 'solid' as const, maxGapS: 0.6 })),
      valueAt: trackAt,
    },
    {
      key: 'rc',
      title: 'RC transport delay',
      unit: 'ms',
      note: 'one-way, all drones',
      weight: 1,
      domain: [0, rcMax],
      ticks: [0, rcMax / 2, rcMax],
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: [
        { droneId: null, t: pt, v: pmean, style: 'solid', maxGapS: 2.5 },
        { droneId: null, t: pt, v: pmax, style: 'dashed', maxGapS: 2.5 },
      ],
      valueAt: () => null,
      tooltipAt: (t) => {
        const p = rowAt(store.plant, t);
        return [
          { key: 'mean', label: 'mean', droneId: null, value: `${f2(p?.rcTransportMeanMs, 1)} ms` },
          { key: 'max', label: 'max', droneId: null, value: `${f2(p?.rcTransportMaxMs, 1)} ms` },
          ...ids.map((id) => {
            const ok = linkOkAt(id, t);
            return { key: id, label: id, droneId: id, value: ok === null ? 'link —' : ok ? 'link OK' : 'link NOT OK' };
          }),
        ];
      },
      bands: linkBands,
    },
    {
      key: 'age',
      title: 'Camera XY obs. age',
      unit: 'ms',
      note: 'estimator health',
      weight: 1,
      domain: [0, ageMax],
      ticks: [0, ageMax / 2, ageMax],
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: ids.map((id) => ({ droneId: id, t: S(id).health.times(), v: S(id).health.view(0), style: 'solid' as const, maxGapS: 1.0 })),
      valueAt: (id, t) => valueAt(S(id).health, 0, t, 1.0),
      tooltipAt: (t) =>
        ids.map((id) => ({
          key: id,
          label: id,
          droneId: id,
          value: `${f2(valueAt(S(id).health, 0, t, 1.0), 0)} ms · ${statusAt(id, t) ?? '—'}`,
        })),
      bands: estBands,
    },
  ];

  const phases = phaseTimeline(store);
  const events: MissionEvent[] = store.events.map((e) => ({
    t: e.t,
    code: e.code,
    severity: e.severity,
    message: e.message,
    droneId: e.droneId,
    phase: e.phase,
    durationS: e.durationS,
    source: e.source,
  }));
  const phaseAt = (t: number) => rowAt(store.mission, t)?.phase ?? (store.samples ? 'STARTING' : 'WAITING');

  return {
    version: store.version,
    source: sourceInfo(adapter),
    droneIds: ids,
    tStart: 0,
    tEnd,
    timeLabel: 'Simulated time since the first sample (min:s)',
    chartLeftPx: 158,
    plots,
    legend: [
      { style: 'solid', label: 'Ground truth' },
      { style: 'dashed', label: 'Command' },
      { style: 'dotted', label: 'Estimate (selected)' },
      { style: 'band', label: 'Estimator not tracking / RC link not OK' },
    ],
    events,
    phases,
    phaseMarks: phases.slice(1).map((p) => ({ t: p.t0, label: p.phase.replace('_', ' ') })),
    arena: { arena: run.effective.arena, geofence: run.effective.geofence, floorPath: floorPath(store, run) },
    phaseAt,
    bodyAt: (id, t) => posAt(S(id).gt, t, 0.5, HOLD_S),
    ghostAt: estAt,
    ribbonAt: (t) => ribbon(store, run, t, phaseAt(t)),
    readout: (id, t): ReadoutRow[] => {
      const g = gtAt(id, t);
      const c = cmdAt(id, t);
      const e = estAt(id, t);
      const st = statusAt(id, t);
      const age = valueAt(S(id).health, 0, t, 1.0);
      const ok = linkOkAt(id, t);
      return [
        { label: 'Altitude (truth)', value: f2(g?.z), unit: 'm', testId: 'ro-truth-z' },
        { label: 'Altitude (cmd)', value: f2(c?.z), unit: 'm', testId: 'ro-cmd-z' },
        { label: 'Altitude (est)', value: f2(e?.z), unit: 'm', testId: 'ro-est-z' },
        { label: 'Tracking XY (truth−cmd)', value: g && c ? Math.hypot(g.x - c.x, g.y - c.y).toFixed(3) : '—', unit: 'm', testId: 'ro-track' },
        { label: 'Estimate error (3D)', value: g && e ? Math.hypot(g.x - e.x, g.y - e.y, g.z - e.z).toFixed(3) : '—', unit: 'm', testId: 'ro-esterr' },
        { label: 'Estimator', value: st ?? '—', unit: '', warn: st && st !== 'TRACKING' ? `Estimator ${st}` : undefined, testId: 'ro-status' },
        { label: 'Camera XY age', value: f2(age, 0), unit: 'ms', testId: 'ro-age' },
        { label: 'RC link', value: ok === null ? '—' : ok ? 'OK' : 'NOT OK', unit: '', warn: ok === false ? 'No RC packet delivered for 0.25 s' : undefined, testId: 'ro-link' },
        { label: 'Position (truth)', value: g ? `${g.x.toFixed(2)}, ${g.y.toFixed(2)}` : '—', unit: 'm' },
      ];
    },
  };
}
