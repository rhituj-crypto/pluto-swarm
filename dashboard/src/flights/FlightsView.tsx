import { useEffect, useMemo, useState } from 'react';
import { FleetHealth } from '../fleet/FleetHealth';
import { ArenaView } from '../components/arena/ArenaView';
import { TelemetryCharts } from '../components/charts/TelemetryCharts';
import { DroneReadout } from '../components/DroneReadout';
import { PlaybackBar } from '../components/PlaybackBar';
import type { DataSourceInfo } from '../data/types';
import { formatClock } from '../format';
import { getJson } from '../hw/client';
import { deriveHw, modelFromHw, type HwModelOptions } from '../hw/model';
import type { FlightData, FlightEntry, FlightList } from '../hw/protocol';
import { HwStore } from '../hw/store';
import { PlaybackClock } from '../playback/clock';
import { ClockContext } from '../playback/hooks';
import { EventLog, MissionTimeline } from '../sim/MissionTimeline';
import { droneColor } from '../theme';

/**
 * Previous Flights (Step 4): the run folders of the hardware launch (read-only, through run_hw_adapter.py), replayed
 * with the same model as the live hardware view. One replay clock drives arena, charts, readout and timeline.
 * Only what was recorded is shown: no command is rebuilt from YAML; missing samples stay gaps.
 */
/** Deep link from Fleet Health / calibration: open the replay on this run id at this system time. */
export interface ReplayTarget {
  drone: string | null;
  at: number | null;
  key: string;
}

interface Props {
  flightId: string | null;
  target?: ReplayTarget | null;
  onOpen: (id: string | null) => void;
  selectedId: string;
  onSelect: (id: string) => void;
}

const n = (v: number | null | undefined, d = 1) => (v === null || v === undefined ? '—' : v.toFixed(d));

function outcomeClass(e: FlightEntry) {
  if (!e.outcome) return 'oc-unknown';
  if (e.outcome.startsWith('COMPLETED')) return 'oc-ok';
  return 'oc-bad';
}

function Library({ list, error, flightId, onOpen }: { list: FlightList | null; error: string | null; flightId: string | null; onOpen: (id: string) => void }) {
  if (error) return <p className="warn-text" data-testid="flights-error">{error}</p>;
  if (!list) return <p className="muted">Loading the flight library…</p>;
  if (!list.exists) return <p className="warn-text" data-testid="flights-error">Log folder not found: <code>{list.logDir}</code>. Start the hardware adapter with <code>--log-dir</code>.</p>;
  if (!list.flights.length) return <p className="muted" data-testid="flights-error">No run folders with record.jsonl or a mission report in <code>{list.logDir}</code>.</p>;
  return (
    <table className="flight-table" data-testid="flight-table">
      <thead>
        <tr>
          <th scope="col">Date</th>
          <th scope="col">Mission</th>
          <th scope="col">Drones</th>
          <th scope="col">Duration</th>
          <th scope="col">Outcome</th>
          <th scope="col">Data</th>
        </tr>
      </thead>
      <tbody>
        {list.flights.map((f) => (
          <tr key={f.id} className={f.id === flightId ? 'is-open' : ''} data-flight={f.id}>
            <td>
              <button type="button" className="link-btn" onClick={() => onOpen(f.id)} data-testid={`open-${f.id}`}>
                {f.date ?? f.id}
              </button>
              <span className="muted small">{f.id}</span>
            </td>
            <td>
              {f.mission ?? '—'}
              {f.dryRun !== null && <span className={`kind-pill ${f.dryRun ? 'is-dry' : 'is-live'}`}>{f.dryRun ? 'dry run' : 'live'}</span>}
            </td>
            <td className="tabular">{f.droneCount ?? '—'}</td>
            <td className="tabular" title={f.durationSource ?? ''}>{f.durationS === null ? '—' : formatClock(f.durationS)}</td>
            <td className={outcomeClass(f)} title={f.outcomeSource ?? ''}>
              {f.outcome ?? 'unknown'}
              {f.stopReason && f.outcome !== 'COMPLETED' && <span className="reason"> {f.stopReason}</span>}
            </td>
            <td className="badges">
              {!f.complete && <span className="badge warn" title={f.incomplete.join('; ')}>incomplete</span>}
              {!f.has.command && <span className="badge" title="No /swarm/desired_trajectory in record.jsonl">no command</span>}
              {!f.mappingRecorded && <span className="badge" title="No manifest and no detections: marker mapping unknown">mapping unknown</span>}
              {f.files.manifest && <span className="badge ok">manifest</span>}
            </td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

function sourceFor(f: FlightData): DataSourceInfo {
  if (f.settings.manifest?.fixture) {
    return { kind: 'fixture', label: 'Test data (fixture recording)', detail: 'Recording written by the dashboard tests (hw_fixture.write_recording). Not a flight.', live: false };
  }
  const dry = f.entry.dryRun;
  return {
    kind: 'replay',
    label: dry === true ? 'Recorded dry run' : dry === false ? 'Recorded hardware flight' : 'Recorded flight',
    detail: `Replay of ${f.entry.id}/record.jsonl (read-only). Estimates and telemetry are thinned to 5 Hz by the recorder.`,
    live: false,
  };
}

function Settings({ f }: { f: FlightData }) {
  const man = f.settings.manifest;
  const rc = f.settings.recorderConfig as Record<string, unknown>;
  const rep = f.settings.report;
  const eff = (man?.effective ?? {}) as Record<string, unknown>;
  return (
    <div className="flight-settings" data-testid="flight-settings">
      <h3>Recorded with this run</h3>
      {man && !man.error ? (
        <dl className="settings-grid compact">
          <div className="setting"><dt>Code</dt><dd data-testid="set-code">{man.code?.revision ? `${man.code.revision.slice(0, 10)}${man.code.dirty ? ' (uncommitted changes)' : ''}` : 'not recorded'}</dd></div>
          <div className="setting"><dt>Task</dt><dd>{String(eff.task ?? '—')}</dd></div>
          <div className="setting"><dt>Wave</dt><dd>{n(eff.waveSeconds as number)} s · period {n(eff.wavePeriodS as number)} s</dd></div>
          <div className="setting"><dt>Hover</dt><dd>{n(eff.hoverHeightM as number, 2)} m</dd></div>
          <div className="setting"><dt>Stagger</dt><dd>{n(eff.staggerS as number, 2)} s</dd></div>
          <div className="setting"><dt>Dry run</dt><dd>{String(eff.dryRun ?? '—')}</dd></div>
          <div className="setting"><dt>Camera</dt><dd>{man.camera?.label ?? man.camera?.mode ?? '—'}</dd></div>
          {man.selection !== undefined && <div className="setting"><dt>Selection</dt><dd>{man.selection || 'all drones'}</dd></div>}
        </dl>
      ) : (
        <p className="muted" data-testid="no-manifest">
          No manifest (runs before 2026-12-05). Recorded: {Object.entries(rc).filter(([k]) => k !== 'manifest').map(([k, v]) => `${k} ${JSON.stringify(v)}`).join(' · ') || 'nothing'}
          {rep?.config && <> · report: {Object.entries(rep.config).map(([k, v]) => `${k} ${JSON.stringify(v)}`).join(' · ')}</>}
          {man?.error && <span className="warn-text"> · {man.error}</span>}
        </p>
      )}
      <h3>Drone mapping</h3>
      <table className="state-table per-drone" data-testid="flight-mapping">
        <thead>
          <tr><th scope="col">Run id</th><th scope="col">Marker</th><th scope="col">Physical drone</th><th scope="col">Source</th></tr>
        </thead>
        <tbody>
          {f.mapping.map((m, i) => (
            <tr key={m.runId} data-run={m.runId}>
              <th scope="row"><span className="run-pill" style={{ '--drone': droneColor(i) } as React.CSSProperties}>run {m.runId}</span></th>
              <td>{m.markerId === null ? <span className="warn-text">not recorded</span> : `m${m.markerId}`}</td>
              <td>{m.physical ?? <span className="muted">unknown</span>}{m.physical && !m.certain && <span className="badge warn">uncertain</span>}</td>
              <td className="reason">{m.certain ? 'manifest' : [m.markerSource && `marker from ${m.markerSource}`, m.physicalSource && `physical from ${m.physicalSource}`].filter(Boolean).join(' · ') || 'not recorded'}</td>
            </tr>
          ))}
        </tbody>
      </table>
    </div>
  );
}

function Replay({ data, selectedId, onSelect, target }: { data: FlightData; selectedId: string; onSelect: (id: string) => void; target?: ReplayTarget | null }) {
  const [focus, setFocus] = useState<'fleet' | 'one'>(target?.drone ? 'one' : 'fleet');
  const store = useMemo(() => {
    const s = new HwStore();
    s.apply(data.batch);
    return s;
  }, [data]);
  const [clock] = useState(() => new PlaybackClock(0, 0, false));
  useEffect(() => {
    clock.pause();
    clock.setDuration(store.latest);
    clock.seek(target?.at !== null && target?.at !== undefined && store.t0 !== null ? Math.max(0, Math.min(store.latest, target.at - store.t0)) : 0);
  }, [clock, store, target]);
  useEffect(() => {
    if (target?.drone && store.droneIds.includes(target.drone)) onSelect(target.drone);
    // only when a new deep link arrives
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [target?.key, store]);
  useEffect(() => () => clock.dispose(), [clock]);
  const derived = useMemo(() => deriveHw(store), [store]);
  useEffect(() => {
    if (import.meta.env.DEV) {
      // Dev-only handle for automated replay checks (not in production builds).
      (window as unknown as Record<string, unknown>).__plutoReplay = { clock, store, derived, data };
    }
  }, [clock, store, derived, data]);
  const source = sourceFor(data);
  const identity = useMemo(() => {
    const out: HwModelOptions['identity'] = {};
    for (const m of data.mapping) {
      out[m.runId] = {
        marker: m.markerId === null ? 'not recorded' : String(m.markerId),
        physical: m.physical ? `${m.physical}${m.certain ? '' : ' (uncertain)'}` : 'unknown',
        certain: m.certain,
      };
    }
    return out;
  }, [data]);
  const ids = store.droneIds;
  const sel = ids.includes(selectedId) ? selectedId : (ids[0] ?? 'D1');
  const model = useMemo(() => {
    const eff = (data.settings.manifest?.effective ?? {}) as { arena?: { sizeX?: number; sizeY?: number } };
    return modelFromHw(store, derived, {
      source,
      timeLabel: 'Time since the first recorded sample (min:s)',
      arena: { halfXM: (eff.arena?.sizeX ?? 3) / 2, halfYM: (eff.arena?.sizeY ?? 3) / 2 },
      task: data.entry.mission,
      focus,
      selectedId: sel,
      holdS: 0,
      dryRun: data.entry.dryRun,
      liftoff: data.liftoff,
      atAltitude: data.atAltitude,
      identity,
    });
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [store, derived, data, focus, sel, identity, source.label]);
  const sep = derived.separation;
  const rms = (id: string) => {
    const v = Array.from(derived.tracking[id]?.xy ?? []).filter(Number.isFinite);
    return v.length ? Math.sqrt(v.reduce((a, b) => a + b * b, 0) / v.length) : null;
  };
  const has = data.entry.has;

  return (
    <ClockContext.Provider value={clock}>
      <div className="replay" data-testid="replay">
        <section className="panel arena-panel" aria-label="3D arena">
          <ArenaView model={model} selectedId={sel} onSelect={onSelect} bodyLabel="Drone at its recorded estimate" ghostLabel="Recorded command" ribbonLabel="Recorded commanded positions" />
          <div className={`source-banner src-${source.kind}`} role="note" title={source.detail}>
            <span className="source-dot" aria-hidden />
            <strong data-testid="replay-source">{source.label}</strong>
            <span>· {data.entry.id}</span>
          </div>
          <div className="availability" data-testid="availability">
            <span className={has.command ? 'ok-text' : 'warn-text'} data-testid="avail-command">Command: {has.command ? 'recorded' : 'not recorded (older recording): tracking error unavailable'}</span>
            <span className="warn-text" data-testid="avail-video">Video: not recorded</span>
            {!data.entry.complete && <span className="warn-text" data-testid="avail-incomplete">Incomplete: {data.entry.incomplete.join('; ')}</span>}
          </div>
        </section>
        <section className="panel playback-panel">
          <div className="focus-switch" role="group" aria-label="Drones shown">
            <button type="button" aria-pressed={focus === 'fleet'} onClick={() => setFocus('fleet')} data-testid="focus-fleet">Whole fleet</button>
            <button type="button" aria-pressed={focus === 'one'} onClick={() => setFocus('one')} data-testid="focus-one">Only {sel}</button>
          </div>
          <PlaybackBar events={model.events} />
          <MissionTimeline model={model} />
        </section>
        <section className="panel telemetry-panel" aria-labelledby="replay-telemetry-title">
          <h2 id="replay-telemetry-title" className="panel-title">Telemetry</h2>
          <div className="telemetry-grid">
            <DroneReadout model={model} selectedId={sel} onSelect={onSelect} recentEvents={4} />
            <TelemetryCharts model={model} selectedId={sel} onSelect={onSelect} label="Recorded altitude, XY tracking error, battery, throttle sent and link RTT" />
          </div>
        </section>
        <section className="panel summary-panel">
          <div className="run-summary" data-testid="flight-summary">
            <h3>Flight summary</h3>
            <p data-testid="closest-sep">
              Closest estimated separation:{' '}
              {sep ? (
                <button type="button" className="link-btn" onClick={() => clock.seek(sep.t)} data-testid="sep-jump">
                  {sep.d.toFixed(3)} m between {sep.a} and {sep.b} at {formatClock(sep.t)}
                </button>
              ) : (
                <span className="muted">not available (fewer than two drones with fresh, aligned estimates)</span>
              )}
              {sep && <span className="muted small"> · from {sep.instants} instants with ≥ 2 fresh estimates (≤ 0.5 s sample spacing)</span>}
            </p>
            <table className="state-table per-drone">
              <thead>
                <tr><th scope="col">Run id</th><th scope="col">XY error RMS (est vs cmd)</th><th scope="col">Battery start → min</th><th scope="col">Max height</th></tr>
              </thead>
              <tbody>
                {ids.map((id, i) => {
                  const b = data.summary?.battery[id];
                  return (
                    <tr key={id}>
                      <th scope="row"><span className="run-pill" style={{ '--drone': droneColor(i) } as React.CSSProperties}>{id}</span></th>
                      <td className="tabular" data-testid={`rms-${id}`}>{has.command ? `${n(rms(id), 3)} m` : 'no command recorded'}</td>
                      <td className="tabular">{b ? `${b[0].toFixed(2)} → ${b[1].toFixed(2)} V` : '—'}</td>
                      <td className="tabular">{data.summary?.zMax[id] !== undefined ? `${data.summary.zMax[id]!.toFixed(2)} m` : '—'}</td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
            <Settings f={data} />
          </div>
          <EventLog model={model} />
        </section>
      </div>
    </ClockContext.Provider>
  );
}

export function FlightsView({ flightId, target, onOpen, selectedId, onSelect }: Props) {
  const [list, setList] = useState<FlightList | null>(null);
  const [listError, setListError] = useState<string | null>(null);
  const [listVersion, setListVersion] = useState(0);
  const [loaded, setLoaded] = useState<{ id: string; data: FlightData | null; error: string | null } | null>(null);

  useEffect(() => {
    let alive = true;
    void getJson<FlightList>('/hw/api/flights').then((r) => {
      if (!alive) return;
      if (r.ok && r.body) {
        setList(r.body);
        setListError(null);
      } else setListError(`Flight library not reachable (${r.error ?? `HTTP ${r.status}`}). Start: python3 dashboard/adapter/run_hw_adapter.py --log-dir <folder>`);
    });
    return () => {
      alive = false;
    };
  }, [listVersion]);
  useEffect(() => {
    if (!flightId) return;
    let alive = true;
    void getJson<FlightData>(`/hw/api/flights/${encodeURIComponent(flightId)}`).then((r) => {
      if (!alive) return;
      if (r.ok && r.body) setLoaded({ id: flightId, data: r.body, error: null });
      else
        setLoaded({
          id: flightId,
          data: null,
          error: `Could not load ${flightId}: ${(r.body as unknown as { errors?: string[] })?.errors?.join('; ') ?? r.error ?? `HTTP ${r.status}`}`,
        });
    });
    return () => {
      alive = false;
    };
  }, [flightId]);
  const current = flightId && loaded?.id === flightId ? loaded : null;
  const loading = !!flightId && !current;
  const data = current?.data ?? null;
  const loadError = current?.error ?? null;
  const reload = () => setListVersion((v) => v + 1);

  return (
    <main className="flights">
      <section className="panel flight-library" aria-labelledby="lib-title">
        <h2 id="lib-title" className="panel-title">
          Flight library <span className="muted small">{list?.logDir ?? ''}</span>
          <button type="button" className="ghost-btn" onClick={reload}>Refresh</button>
        </h2>
        <Library list={list} error={listError} flightId={flightId} onOpen={(id) => onOpen(id)} />
        {list?.errors.map((e) => <p key={e} className="warn-text">{e}</p>)}
      </section>
      {loading && <p className="muted" data-testid="flight-loading">Loading {flightId}…</p>}
      {loadError && <p className="warn-text" data-testid="flight-load-error">{loadError}</p>}
      {data && !loading && <Replay key={data.entry.id + (target?.key ?? '')} data={data} selectedId={selectedId} onSelect={onSelect} target={target} />}
      <FleetHealth />
    </main>
  );
}
