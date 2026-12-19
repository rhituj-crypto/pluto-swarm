/**
 * Live Demo: the Step 1 sample recording as a TelemetryModel. Same plots, labels and limits as Step 1.
 */
import {
  droneSampleAt,
  formationAt,
  phaseAt,
  plannedHeightAt,
  slotPositionAt,
  xyError,
} from '../data/query';
import type { DroneSample, MissionRecording, Vec3 } from '../data/types';
import { niceMax, range } from './scale';
import type { Band, PlotSpec, ReadoutRow, SeriesLine, TelemetryModel } from './model';

const RIBBON_SEGMENTS = 240;

function series(rec: MissionRecording, id: string, get: (s: DroneSample) => number) {
  const s = rec.samples[id]!;
  const t = new Float64Array(s.length);
  const v = new Float64Array(s.length);
  s.forEach((x, i) => {
    t[i] = x.t;
    v[i] = get(x);
  });
  return { t, v };
}

export function modelFromRecording(rec: MissionRecording): TelemetryModel {
  const { meta, events } = rec;
  const ids = meta.droneIds;
  const all = ids.flatMap((id) => rec.samples[id]!);
  const at = (id: string, t: number) => droneSampleAt(rec.samples[id]!, t);

  const xyMax = niceMax(Math.max(...all.map(xyError)) * 1.1, [0.05, 0.1, 0.15, 0.2, 0.3, 0.5]);
  const ageMax = niceMax(Math.max(meta.limits.maxObsAgeMs, ...all.map((s) => s.obsAgeMs)) * 1.05, [100, 200, 400, 500, 750, 1000]);
  const rttMax = niceMax(Math.max(meta.limits.maxLinkRttMs, ...all.map((s) => s.linkRttMs)) * 1.05, [50, 100, 160, 200, 300, 500]);
  const altMax = niceMax(Math.max(...all.map((s) => Math.max(s.est.z, s.cmd.z))) * 1.05, [0.8, 1.0, 1.2, 1.4, 1.6, 2.0, 2.4]);

  const bands: Band[] = events
    .filter((e) => e.durationS && e.severity !== 'info')
    .map((e) => ({ t0: e.t, t1: e.t + e.durationS!, kind: 'warning' as const }));

  const lines = (get: (s: DroneSample) => number, cmd?: (s: DroneSample) => number): SeriesLine[] =>
    ids.flatMap((id) => {
      const out: SeriesLine[] = [];
      if (cmd) out.push({ droneId: id, ...series(rec, id, cmd), style: 'dashed' });
      out.push({ droneId: id, ...series(rec, id, get), style: 'solid' });
      return out;
    });

  const tip = (key: string, get: (s: DroneSample) => number, digits: number, unit: string, cmd?: (s: DroneSample) => number) =>
    (t: number) =>
      ids.map((id) => {
        const s = at(id, t);
        const c = cmd ? ` / cmd ${cmd(s).toFixed(2)}` : '';
        return { key: `${key}-${id}`, label: id, droneId: id, value: `${get(s).toFixed(digits)}${c} ${unit}` };
      });

  const est = (s: DroneSample) => s.est.z;
  const cmdZ = (s: DroneSample) => s.cmd.z;
  const plots: PlotSpec[] = [
    {
      key: 'alt',
      title: 'Altitude',
      unit: 'm',
      weight: 2.3,
      domain: [0, altMax],
      ticks: range(altMax, altMax > 1.2 ? 0.4 : 0.2),
      tickFormat: (v) => v.toFixed(1),
      digits: 2,
      lines: lines(est, cmdZ),
      valueAt: (id, t) => at(id, t).est.z,
      tooltipAt: tip('alt', est, 2, 'm', cmdZ),
      bands,
      directLabels: true,
    },
    {
      key: 'xy',
      title: 'XY error',
      unit: 'm',
      weight: 1,
      domain: [0, xyMax],
      ticks: range(xyMax, xyMax <= 0.15 ? 0.05 : 0.1),
      tickFormat: (v) => v.toFixed(2),
      digits: 3,
      lines: lines(xyError),
      valueAt: (id, t) => xyError(at(id, t)),
      tooltipAt: tip('xy', xyError, 3, 'm'),
      bands,
    },
    {
      key: 'rtt',
      title: 'Link RTT',
      unit: 'ms',
      weight: 1,
      domain: [0, rttMax],
      ticks: [0, rttMax / 2, rttMax].map(Math.round),
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: lines((s) => s.linkRttMs),
      valueAt: (id, t) => at(id, t).linkRttMs,
      tooltipAt: tip('rtt', (s) => s.linkRttMs, 0, 'ms'),
      limit: { value: meta.limits.maxLinkRttMs, label: `limit ${meta.limits.maxLinkRttMs}` },
      bands,
    },
    {
      key: 'age',
      title: 'Obs. age',
      unit: 'ms',
      weight: 1,
      domain: [0, ageMax],
      ticks: [0, ageMax / 2, ageMax].map(Math.round),
      tickFormat: (v) => v.toFixed(0),
      digits: 0,
      lines: lines((s) => s.obsAgeMs),
      valueAt: (id, t) => at(id, t).obsAgeMs,
      tooltipAt: tip('age', (s) => s.obsAgeMs, 0, 'ms'),
      limit: { value: meta.limits.maxObsAgeMs, label: `limit ${meta.limits.maxObsAgeMs}` },
      bands,
    },
  ];

  const phaseEvents = events.filter((e) => e.phase);
  const phases = phaseEvents.map((e, i) => ({
    t0: e.t,
    t1: phaseEvents[i + 1]?.t ?? meta.durationS,
    phase: e.phase!,
  }));

  const f = meta.formation;
  const n = ids.length;
  const floor: [number, number][] = [];
  for (let i = 0; i <= 160; i++) {
    const a = (i / 160) * Math.PI * 2;
    floor.push([f.centerXY[0] + f.radiusM * Math.cos(a), f.centerXY[1] + f.radiusM * Math.sin(a)]);
  }

  const over = (v: number, lim: number) => (v > lim ? `Above limit ${lim} ms` : undefined);

  return {
    version: 1,
    source: meta.source,
    droneIds: ids,
    tStart: 0,
    tEnd: meta.durationS,
    timeLabel: 'Time (min:s)',
    plots,
    legend: [
      { style: 'solid', label: 'Estimated' },
      { style: 'dashed', label: 'Commanded' },
      { style: 'band', label: 'Warning event' },
    ],
    events,
    phases,
    phaseMarks: phases.filter((p) => p.phase !== 'PREFLIGHT').map((p) => ({ t: p.t0, label: p.phase.replace('_', ' ') })),
    arena: { arena: meta.arena, floorPath: { points: floor, closed: true } },
    phaseAt: (t) => phaseAt(events, t),
    bodyAt: (id, t) => at(id, t).est, // Step 1: models drawn at the ESTIMATED position
    ribbonAt: (t) => {
      const state = formationAt(rec.formation, t);
      const phase = phaseAt(events, t);
      const points: Vec3[] = [];
      const slot: number[] = [];
      const [cx, cy] = f.centerXY;
      for (let k = 0; k <= RIBBON_SEGMENTS; k++) {
        const ang = (k / RIBBON_SEGMENTS) * Math.PI * 2;
        points.push({ x: cx + f.radiusM * Math.cos(ang), y: cy + f.radiusM * Math.sin(ang), z: plannedHeightAt(f, state, ang) });
        slot.push(slotPositionAt(f, n, state.rotationRad, ang));
      }
      return {
        points,
        slot,
        closed: true,
        level: phase === 'LAND' || phase === 'MISSION_END' ? 0.25 : 1,
        twistPhase: state.wavePhaseRad * 0.5,
      };
    },
    readout: (id, t): ReadoutRow[] => {
      const d = at(id, t);
      return [
        { label: 'Altitude (est)', value: d.est.z.toFixed(2), unit: 'm' },
        { label: 'Altitude (cmd)', value: d.cmd.z.toFixed(2), unit: 'm' },
        { label: 'XY error', value: xyError(d).toFixed(3), unit: 'm' },
        { label: 'Link RTT', value: d.linkRttMs.toFixed(0), unit: 'ms', warn: over(d.linkRttMs, meta.limits.maxLinkRttMs) },
        { label: 'Obs. age', value: d.obsAgeMs.toFixed(0), unit: 'ms', warn: over(d.obsAgeMs, meta.limits.maxObsAgeMs) },
        { label: 'Position (est)', value: `${d.est.x.toFixed(2)}, ${d.est.y.toFixed(2)}`, unit: 'm' },
      ];
    },
  };
}
