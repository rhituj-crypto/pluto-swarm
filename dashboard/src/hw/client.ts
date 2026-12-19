/**
 * Browser side of the READ-ONLY hardware adapter (run_hw_adapter.py): WebSocket /hw/ws + GET /hw/api/*.
 * Separate from the Simulation tab's SimClient (/ws, run_adapter.py): another process, port and ROS domain.
 * The client only ever sends GET requests; the WebSocket carries nothing from the browser but pings.
 */
import type { DataSourceInfo } from '../data/types';
import type { HwAdapterInfo, HwMessage, HwStatus, MissionSetupResponse } from './protocol';
import { HwStore } from './store';

export type HwConnection = 'connecting' | 'open' | 'closed';
/** A topic with no message for this long is shown stale [s]. */
export const HW_STALE_S = 3;

export interface HwSnapshot {
  connection: HwConnection;
  adapter: HwAdapterInfo | null;
  store: HwStore;
  status: (HwStatus & { receivedWall: number }) | null;
  setup: MissionSetupResponse | null;
  setupError: string | null;
  version: number;
}

export type HwDataState = 'no-adapter' | 'no-ros' | 'waiting' | 'live' | 'stale';

export function hwDataState(s: HwSnapshot): HwDataState {
  if (s.connection !== 'open') return 'no-adapter';
  const st = s.status;
  if (s.adapter && !s.adapter.rosAvailable && s.adapter.feed !== 'fixture') return 'no-ros';
  if (!st || !Object.keys(st.ages).length) return 'waiting';
  const ages = Object.entries(st.ages).filter(([k]) => k.startsWith('tel/') || k.startsWith('est/'));
  if (!ages.length) return 'waiting';
  return Math.min(...ages.map(([, a]) => a)) > HW_STALE_S ? 'stale' : 'live';
}

/** "Hardware", "Dry run" or "Test data (fixture)": from the adapter feed and the dry_run flag the stack reports. */
export function hwSourceInfo(s: Pick<HwSnapshot, 'adapter' | 'status'>): DataSourceInfo {
  if (s.adapter?.feed === 'fixture') {
    return {
      kind: 'fixture',
      label: 'Test data (fixture)',
      detail: 'run_hw_adapter.py --fixture: synthetic hardware-shaped messages. No ROS, no drones, no camera.',
      live: true,
    };
  }
  if (s.adapter?.feed === 'none') {
    return {
      kind: 'replay',
      label: 'Logs only (no ROS)',
      detail: 'run_hw_adapter.py --no-ros: Mission Setup files, saved flight logs, calibration preview and Fleet Health only. No live data.',
      live: false,
    };
  }
  const dry = s.status?.dryRun;
  const where = s.adapter ? `ROS_DOMAIN_ID ${s.adapter.domainId}` : 'the hardware ROS domain';
  if (dry === true) {
    return { kind: 'dryrun', label: 'Dry run', detail: `Hardware stack in dry run (dry_run:=true, reported on /swarm/Dn/telemetry): never armed, no stick commands. Subscribed read-only on ${where}.`, live: true };
  }
  if (dry === false) {
    return { kind: 'hardware', label: 'Hardware', detail: `Hardware stack, dry_run false: drones may be armed and flown. Subscribed read-only on ${where}.`, live: true };
  }
  return { kind: 'hardware', label: 'Hardware (dry run unknown)', detail: `No telemetry yet, so dry_run is not known. Read-only on ${where}.`, live: true };
}

export class HwClient {
  private ws: WebSocket | null = null;
  private listeners = new Set<() => void>();
  private snap: HwSnapshot = {
    connection: 'closed',
    adapter: null,
    store: new HwStore(),
    status: null,
    setup: null,
    setupError: null,
    version: 0,
  };
  private retry = 0;
  private retryTimer = 0;
  private flushTimer = 0;
  private dirty = false;
  private started = false;

  getSnapshot = (): HwSnapshot => this.snap;

  subscribe = (fn: () => void): (() => void) => {
    this.listeners.add(fn);
    return () => this.listeners.delete(fn);
  };

  private emit(patch: Partial<HwSnapshot>) {
    this.snap = { ...this.snap, ...patch, version: this.snap.version + 1 };
    this.listeners.forEach((fn) => fn());
  }

  start() {
    if (this.started) return;
    this.started = true;
    this.connect();
    void this.loadSetup();
    this.flushTimer = window.setInterval(() => {
      if (this.dirty) {
        this.dirty = false;
        this.emit({});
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

  /** Re-read mission.yaml / hardware.yaml (the adapter reads the files on every request). */
  async loadSetup() {
    try {
      const r = await fetch('/hw/api/setup', { cache: 'no-store' });
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      this.emit({ setup: (await r.json()) as MissionSetupResponse, setupError: null });
    } catch (e) {
      this.emit({ setupError: `Hardware adapter not reachable (${String(e)}). Start: python3 dashboard/adapter/run_hw_adapter.py` });
    }
  }

  private connect() {
    if (!this.started) return;
    this.emit({ connection: 'connecting' });
    const proto = window.location.protocol === 'https:' ? 'wss' : 'ws';
    let ws: WebSocket;
    try {
      ws = new WebSocket(`${proto}://${window.location.host}/hw/ws`);
    } catch {
      this.scheduleRetry();
      return;
    }
    this.ws = ws;
    ws.onopen = () => {
      this.retry = 0;
      // a fresh connection replays the adapter's whole buffer: start from an empty store
      this.emit({ connection: 'open', store: new HwStore() });
      if (this.snap.setupError) void this.loadSetup();
    };
    ws.onmessage = (ev) => {
      try {
        this.handle(JSON.parse(String(ev.data)) as HwMessage);
      } catch (e) {
        console.warn('hardware adapter message not understood', e);
      }
    };
    ws.onclose = () => {
      if (this.ws !== ws) return;
      this.ws = null;
      this.emit({ connection: 'closed' });
      this.scheduleRetry();
    };
  }

  private scheduleRetry() {
    if (!this.started) return;
    const ms = Math.min(5000, 500 * 2 ** this.retry++);
    this.retryTimer = window.setTimeout(() => this.connect(), ms);
  }

  private handle(m: HwMessage) {
    if (m.type === 'hello') this.emit({ adapter: m.adapter });
    else if (m.type === 'hwbatch') {
      this.snap.store.apply(m);
      this.dirty = true;
    } else if (m.type === 'hwstatus') this.emit({ status: { ...m, receivedWall: Date.now() / 1000 } });
  }
}

/** Polls a read-only JSON endpoint while mounted (camera status relays). */
export async function getJson<T>(url: string): Promise<{ ok: boolean; status: number; body: T | null; error?: string }> {
  try {
    const r = await fetch(url, { cache: 'no-store' });
    const text = await r.text();
    let body: T | null = null;
    try {
      body = text ? (JSON.parse(text) as T) : null;
    } catch {
      body = null;
    }
    return { ok: r.ok, status: r.status, body };
  } catch (e) {
    return { ok: false, status: 0, body: null, error: String(e) };
  }
}
