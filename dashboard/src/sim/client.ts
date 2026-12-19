/**
 * Browser side of the dashboard adapter: one WebSocket (/ws) for state + telemetry, REST for start/stop.
 * In development Vite proxies /ws and /api to the adapter (vite.config.ts); a built dashboard is served
 * by the adapter itself, so the same relative URLs work in both cases.
 */
import type {
  AdapterInfo,
  Heartbeat,
  LaunchOptions,
  ProcessSnapshot,
  RunInfo,
  ServerMessage,
  StartRequest,
} from './protocol';
import { RunStore } from './store';

export type Connection = 'connecting' | 'open' | 'closed';

/** Data freshness shown on the page. */
export type DataState =
  | 'no-adapter' // adapter not reachable
  | 'idle' // no run yet
  | 'waiting' // run starting, no samples yet
  | 'live' // samples arriving
  | 'stale' // run active but no new samples for STALE_S
  | 'ended'; // run finished; buffer kept for browsing

export const STALE_S = 3;

export interface SimSnapshot {
  connection: Connection;
  /** Times the socket was lost after being open. */
  disconnects: number;
  adapter: AdapterInfo | null;
  options: LaunchOptions | null;
  process: ProcessSnapshot | null;
  run: RunInfo | null;
  store: RunStore | null;
  heartbeat: (Heartbeat & { receivedWall: number }) | null;
  /** Bumps on every status change and (throttled) on new data. */
  version: number;
}

export interface StartResult {
  ok: boolean;
  status: number;
  errors: string[];
  warnings: string[];
}

const ACTIVE = new Set(['starting', 'running']);

export class SimClient {
  private ws: WebSocket | null = null;
  private listeners = new Set<() => void>();
  private snap: SimSnapshot = {
    connection: 'closed',
    disconnects: 0,
    adapter: null,
    options: null,
    process: null,
    run: null,
    store: null,
    heartbeat: null,
    version: 0,
  };
  private retry = 0;
  private retryTimer = 0;
  private flushTimer = 0;
  private dirty = false;
  private started = false;
  private wasOpen = false;

  getSnapshot = (): SimSnapshot => this.snap;

  subscribe = (fn: () => void): (() => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };

  private emit(patch: Partial<SimSnapshot>) {
    this.snap = { ...this.snap, ...patch, version: this.snap.version + 1 };
    this.listeners.forEach((fn) => fn());
  }

  /** Connect once; reconnects by itself. Safe to call repeatedly. */
  start() {
    if (this.started) return;
    this.started = true;
    this.connect();
    // telemetry is applied as it arrives but re-rendered at most 5x per second
    this.flushTimer = window.setInterval(() => {
      if (this.dirty) {
        this.dirty = false;
        this.emit({});
      } else if (this.snap.store && this.snap.heartbeat) {
        this.emit({}); // keeps the stale / waiting indicators current
      }
    }, 200);
  }

  stopAll() {
    this.started = false;
    window.clearInterval(this.flushTimer);
    window.clearTimeout(this.retryTimer);
    this.ws?.close();
    this.ws = null;
  }

  private url() {
    const proto = window.location.protocol === 'https:' ? 'wss' : 'ws';
    return `${proto}://${window.location.host}/ws`;
  }

  private connect() {
    if (!this.started) return;
    this.emit({ connection: 'connecting' });
    let ws: WebSocket;
    try {
      ws = new WebSocket(this.url());
    } catch {
      this.scheduleRetry();
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.retry = 0;
      this.wasOpen = true;
      this.emit({ connection: 'open' });
    };
    ws.onmessage = (ev) => {
      try {
        this.handle(JSON.parse(String(ev.data)) as ServerMessage);
      } catch (e) {
        console.warn('adapter message not understood', e);
      }
    };
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ws = null;
      this.emit({
        connection: 'closed',
        disconnects: this.snap.disconnects + (this.wasOpen ? 1 : 0),
        heartbeat: null,
      });
      this.wasOpen = false;
      this.scheduleRetry();
    };
  }

  private scheduleRetry() {
    if (!this.started) return;
    const delay = Math.min(5000, 500 * 2 ** this.retry++);
    this.retryTimer = window.setTimeout(() => this.connect(), delay);
  }

  private newRun(run: RunInfo) {
    // Always a fresh buffer: the adapter follows every 'run' with the full batch of that run.
    this.emit({ run, store: new RunStore(run.runId, run.config.droneIds) });
  }

  private handle(m: ServerMessage) {
    switch (m.type) {
      case 'hello':
        this.emit({ adapter: m.adapter, options: m.options, process: m.process });
        break;
      case 'run':
        this.newRun(m);
        break;
      case 'process': {
        const { type: _t, ...p } = m;
        void _t;
        this.emit({ process: p });
        break;
      }
      case 'heartbeat':
        this.emit({ heartbeat: { ...m, receivedWall: performance.now() } });
        break;
      case 'batch':
        if (this.snap.store?.apply(m)) this.dirty = true;
        break;
    }
  }

  async startRun(req: StartRequest): Promise<StartResult> {
    try {
      const r = await fetch('/api/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(req),
      });
      const body = (await r.json().catch(() => ({}))) as { errors?: string[]; warnings?: string[] };
      return {
        ok: r.ok,
        status: r.status,
        errors: body.errors ?? (r.ok ? [] : [`HTTP ${r.status}`]),
        warnings: body.warnings ?? [],
      };
    } catch (e) {
      return { ok: false, status: 0, errors: [`Adapter not reachable: ${String(e)}`], warnings: [] };
    }
  }

  async stopRun(): Promise<StartResult> {
    try {
      const r = await fetch('/api/stop', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}' });
      const body = (await r.json().catch(() => ({}))) as { errors?: string[] };
      return { ok: r.ok, status: r.status, errors: body.errors ?? (r.ok ? [] : [`HTTP ${r.status}`]), warnings: [] };
    } catch (e) {
      return { ok: false, status: 0, errors: [`Adapter not reachable: ${String(e)}`], warnings: [] };
    }
  }
}

export function isActive(p: ProcessSnapshot | null): boolean {
  return !!p && ACTIVE.has(p.state);
}

/** Freshness of the data on screen. */
export function dataState(s: SimSnapshot): DataState {
  if (s.connection !== 'open') return 'no-adapter';
  const store = s.store;
  const active = isActive(s.process) && s.process?.runId === s.run?.runId;
  if (!store) return 'idle';
  if (!active) return store.samples ? 'ended' : 'idle';
  if (!store.samples) return 'waiting';
  const age = s.heartbeat?.rosAgeS ?? (store.lastDataWall === null ? null : (performance.now() - store.lastDataWall) / 1000);
  return age !== null && age > STALE_S ? 'stale' : 'live';
}
