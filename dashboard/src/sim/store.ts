/**
 * Buffered telemetry of ONE simulator run, kept apart per stream:
 *   gt   /swarm/Dn/ground_truth       (simulator truth; where the drone models are drawn)
 *   est  /swarm/Dn/estimated_state    (estimator output; optional overlay)
 *   cmd  /swarm/desired_trajectory    (controller reference = command)
 *   health /swarm/Dn/estimator_health, link /swarm/Dn/telemetry link_ok
 * Every time is ROS simulated time minus the run's t0 (first simulated time the adapter saw).
 * A new run id replaces the whole store, so nothing of a previous run is ever drawn.
 */
import type { Batch, BatchEvent, MetricsRow, MissionRow, PlantRow } from './protocol';

/** Growable columns of numbers sorted by t. */
export class Series {
  t: Float64Array;
  cols: Float64Array[];
  n = 0;

  constructor(ncols: number, cap = 1024) {
    this.t = new Float64Array(cap);
    this.cols = Array.from({ length: ncols }, () => new Float64Array(cap));
  }

  private grow() {
    const cap = this.t.length * 2;
    const g = (a: Float64Array) => {
      const b = new Float64Array(cap);
      b.set(a);
      return b;
    };
    this.t = g(this.t);
    this.cols = this.cols.map(g);
  }

  push(t: number, vals: number[]) {
    if (this.n === this.t.length) this.grow();
    // samples of one topic arrive in order; keep sorted if one does not
    let i = this.n;
    while (i > 0 && this.t[i - 1]! > t) i--;
    if (i < this.n) {
      this.t.copyWithin(i + 1, i, this.n);
      this.cols.forEach((c) => c.copyWithin(i + 1, i, this.n));
    }
    this.t[i] = t;
    this.cols.forEach((c, k) => (c[i] = vals[k] ?? NaN));
    this.n++;
  }

  view(k: number): Float64Array {
    return this.cols[k]!.subarray(0, this.n);
  }

  times(): Float64Array {
    return this.t.subarray(0, this.n);
  }

  get last(): number {
    return this.n ? this.t[this.n - 1]! : NaN;
  }
}

export interface DroneStreams {
  gt: Series; // x y z
  est: Series; // x y z sigma
  cmd: Series; // x y z
  health: Series; // xyAgeMs zAgeMs maxSigma statusIndex
  healthStatus: string[]; // status names, indexed by health column 3
  link: Series; // ok (1/0)
}

export interface TimedRow<T> {
  t: number;
  v: T;
}

export class RunStore {
  readonly runId: string;
  readonly droneIds: string[];
  t0: number | null = null;
  /** Newest simulated time seen [s since t0]: ground truth stamps and /clock. */
  latest = 0;
  clock: number | null = null;
  missionT0: number | null = null;
  drones: Record<string, DroneStreams> = {};
  plant: TimedRow<PlantRow>[] = [];
  metrics: TimedRow<MetricsRow>[] = [];
  mission: TimedRow<MissionRow>[] = [];
  events: BatchEvent[] = [];
  samples = 0;
  version = 0;
  /** performance.now() of the last batch that carried samples. */
  lastDataWall: number | null = null;
  /** Batches whose t0 differed from this run's t0 (should stay 0). */
  t0Mismatches = 0;

  constructor(runId: string, droneIds: string[]) {
    this.runId = runId;
    this.droneIds = droneIds;
    for (const id of droneIds) {
      this.drones[id] = {
        gt: new Series(3),
        est: new Series(4),
        cmd: new Series(3),
        health: new Series(4, 256),
        healthStatus: [],
        link: new Series(1, 64),
      };
    }
  }

  rel(t: number): number {
    return t - (this.t0 ?? 0);
  }

  apply(b: Batch) {
    if (b.runId !== this.runId) return false;
    if (this.t0 === null && b.t0 !== null) this.t0 = b.t0;
    else if (b.t0 !== null && this.t0 !== null && Math.abs(b.t0 - this.t0) > 1e-6) this.t0Mismatches++;
    if (this.t0 === null) return false; // nothing timed yet
    if (b.clock !== null) this.clock = this.rel(b.clock);
    if (b.missionT0 !== null) this.missionT0 = this.rel(b.missionT0);
    let n = 0;
    const seen = (t: number) => {
      n++;
      if (t > this.latest) this.latest = t;
    };
    const each = <T>(rec: Record<string, T[]> | undefined, fn: (d: DroneStreams, row: T) => void) => {
      if (!rec) return;
      for (const [id, rows] of Object.entries(rec)) {
        const d = this.drones[id];
        if (d) rows.forEach((r) => fn(d, r));
      }
    };
    each(b.gt, (d, r) => {
      const t = this.rel(r[0]!);
      d.gt.push(t, [r[1]!, r[2]!, r[3]!]);
      seen(t);
    });
    each(b.est, (d, r) => {
      const t = this.rel(r[0]!);
      d.est.push(t, [r[1]!, r[2]!, r[3]!, r[4] ?? NaN]);
      n++; // stamped at control time (slightly ahead of sim time): does not move `latest`
    });
    each(b.cmd, (d, r) => {
      const t = this.rel(r[0]!);
      d.cmd.push(t, [r[1]!, r[2]!, r[3]!]);
      n++; // stamped at execution time: does not move `latest`
    });
    each(b.health, (d, r) => {
      const t = this.rel(r[0] as number);
      const status = String(r[1] ?? '?');
      let si = d.healthStatus.indexOf(status);
      if (si < 0) si = d.healthStatus.push(status) - 1;
      const num = (v: unknown) => (typeof v === 'number' ? v : NaN);
      d.health.push(t, [num(r[2]), num(r[3]), num(r[4]), si]);
      n++;
    });
    each(b.link, (d, r) => {
      d.link.push(this.rel(r[0] as number), [r[1] ? 1 : 0]);
      n++;
    });
    for (const [t, v] of b.plant ?? []) this.plant.push({ t: this.rel(t), v });
    for (const [t, v] of b.metrics ?? []) this.metrics.push({ t: this.rel(t), v });
    for (const [t, v] of b.mission ?? []) this.mission.push({ t: this.rel(t), v });
    for (const e of b.events ?? []) this.events.push({ ...e, t: this.rel(e.t) });
    if (b.events?.length) this.events.sort((a, c) => a.t - c.t);
    if (this.clock !== null && this.clock > this.latest) this.latest = this.clock;
    if (n) {
      this.samples += n;
      this.lastDataWall = performance.now();
    }
    this.version++;
    return true;
  }
}
