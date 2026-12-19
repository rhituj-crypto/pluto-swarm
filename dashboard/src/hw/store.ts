/**
 * Buffered hardware telemetry, per RUN id, streams kept apart (estimate / command / telemetry / estimator health).
 * Filled from the live hardware WebSocket (Live Demo) or from one recorded flight (Previous Flights): same code.
 * Times are system time minus t0 (first sample). Nothing is interpolated or filled in here.
 */
import { Series } from '../sim/store';
import type { BatchEvent } from '../sim/protocol';
import type { HwBatch } from './protocol';

export const RUN_IDS = ['D1', 'D2', 'D3', 'D4'];

export interface HwDrone {
  est: Series; // x y z sigma
  cmd: Series; // x y z
  tel: Series; // V/cell, V smoothed, throttle sent, rtt ms, link ok, armed (bridge), fw armed (drone), state index
  telStates: string[]; // bridge link state names, indexed by tel column 7
  health: Series; // xyAgeMs zAgeMs sigma statusIndex
  healthStatus: string[];
}

const num = (v: unknown) => (typeof v === 'number' && Number.isFinite(v) ? v : NaN);
const flag = (v: unknown) => (v === true ? 1 : v === false ? 0 : NaN);

export class HwStore {
  t0: number | null = null;
  latest = 0;
  drones: Record<string, HwDrone> = {};
  events: BatchEvent[] = [];
  version = 0;
  samples = 0;

  constructor() {
    for (const id of RUN_IDS) {
      this.drones[id] = {
        est: new Series(4),
        cmd: new Series(3),
        tel: new Series(8),
        telStates: [],
        health: new Series(4, 256),
        healthStatus: [],
      };
    }
  }

  /** Run ids that have any sample (in id order). */
  get droneIds(): string[] {
    return RUN_IDS.filter((id) => {
      const d = this.drones[id]!;
      return d.est.n + d.cmd.n + d.tel.n + d.health.n > 0;
    });
  }

  hasCommand(): boolean {
    return RUN_IDS.some((id) => this.drones[id]!.cmd.n > 0);
  }

  rel(t: number) {
    return t - (this.t0 ?? 0);
  }

  apply(b: HwBatch) {
    if (this.t0 === null && b.t0 !== null) this.t0 = b.t0;
    if (this.t0 === null) return;
    const seen = (t: number) => {
      this.samples++;
      if (t > this.latest) this.latest = t;
    };
    for (const [id, rows] of Object.entries(b.est ?? {})) {
      const d = this.drones[id];
      if (!d) continue;
      for (const r of rows) {
        const t = this.rel(r[0] as number);
        d.est.push(t, [num(r[1]), num(r[2]), num(r[3]), num(r[4])]);
        seen(t);
      }
    }
    for (const [id, rows] of Object.entries(b.cmd ?? {})) {
      const d = this.drones[id];
      if (!d) continue;
      for (const r of rows) {
        d.cmd.push(this.rel(r[0] as number), [num(r[1]), num(r[2]), num(r[3])]);
        this.samples++; // execution time (slightly ahead): does not move `latest`
      }
    }
    for (const [id, rows] of Object.entries(b.tel ?? {})) {
      const d = this.drones[id];
      if (!d) continue;
      for (const r of rows) {
        const t = this.rel(r[0] as number);
        const st = String(r[8] ?? '');
        let si = d.telStates.indexOf(st);
        if (si < 0) si = d.telStates.push(st) - 1;
        d.tel.push(t, [num(r[1]), num(r[2]), num(r[3]), num(r[4]), flag(r[5]), flag(r[6]), flag(r[7]), si]);
        seen(t);
      }
    }
    for (const [id, rows] of Object.entries(b.health ?? {})) {
      const d = this.drones[id];
      if (!d) continue;
      for (const r of rows) {
        const t = this.rel(r[0] as number);
        const status = String(r[1] ?? '?');
        let si = d.healthStatus.indexOf(status);
        if (si < 0) si = d.healthStatus.push(status) - 1;
        d.health.push(t, [num(r[2]), num(r[3]), num(r[4]), si]);
        seen(t);
      }
    }
    if (b.events?.length) {
      for (const e of b.events) this.events.push({ ...e, t: this.rel(e.t) });
      this.events.sort((a, c) => a.t - c.t);
    }
    this.version++;
  }
}
