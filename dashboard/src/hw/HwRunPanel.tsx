import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import type { HwSnapshot } from './client';

/**
 * Live Demo Run panel (tag hwrun): start the HARDWARE launch from the dashboard, LAND, KILL, Stop.
 * Talks to the hardware adapter's /hw/api/run* (only there when the adapter runs with --control, i.e. ./dashboard.sh).
 * Dry run is the default; a real flight needs the checklist and the typed word FLY.
 */

interface ProcSnap {
  state: 'idle' | 'starting' | 'running' | 'completed' | 'stopped' | 'failed';
  detail: string;
  runId: string | null;
  startedWall: number | null;
  endedWall: number | null;
  exitCode: number | null;
  missionOutcome: string | null;
  command: string;
  consoleTail: string[];
}

interface RunState {
  process: ProcSnap;
  request: { markers: number[]; task: string; waveSeconds: number; dryRun: boolean; command: string } | null;
  checks: {
    trackerRunning: boolean;
    trackerAgeS: number | null;
    trackerMaxAgeS: number;
    otherLaunchPids: number[];
    simulationPids: number[];
    launchAvailable: boolean;
    launchReason: string;
    landAvailable: boolean;
    landReason: string | null;
  };
  flight: { phase: string | null; armed: string[]; dryRun: boolean | null };
  actions: { wall: number; text: string }[];
  tasks: string[];
  waveRange: [number, number];
  flyWord: string;
}

const STATE_LABEL: Record<ProcSnap['state'], string> = {
  idle: 'Idle',
  starting: 'Starting',
  running: 'Running',
  completed: 'Completed',
  stopped: 'Stopped',
  failed: 'Failed',
};

async function post(path: string, body: unknown = {}) {
  try {
    const r = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const j = (await r.json().catch(() => ({}))) as { ok?: boolean; errors?: string[]; needsForce?: boolean };
    return { ok: r.ok && j.ok !== false, errors: j.errors ?? (r.ok ? [] : [`HTTP ${r.status}`]), needsForce: !!j.needsForce };
  } catch (e) {
    return { ok: false, errors: [`adapter not reachable: ${String(e)}`], needsForce: false };
  }
}

function mmss(s: number) {
  const m = Math.floor(s / 60);
  return `${m}:${String(Math.floor(s % 60)).padStart(2, '0')}`;
}

export function HwRunPanel({ snap }: { snap: HwSnapshot }) {
  const [run, setRun] = useState<RunState | null>(null);
  const [unavailable, setUnavailable] = useState<string | null>(null);
  const [markers, setMarkers] = useState<number[]>([]);
  const [task, setTask] = useState('line');
  const [wave, setWave] = useState(18);
  const [real, setReal] = useState(false);
  const [checklist, setChecklist] = useState({ kill: false, placed: false, area: false });
  const [fly, setFly] = useState('');
  const [errors, setErrors] = useState<string[]>([]);
  const [busy, setBusy] = useState(false);
  const [killArmed, setKillArmed] = useState(false);
  const [forceStop, setForceStop] = useState(false);
  const killTimer = useRef<number>(0);
  const [nowS, setNowS] = useState(0);

  const fleet = useMemo(
    () => (snap.setup && snap.setup.ok ? snap.setup.drones.map((d) => ({ marker: d.markerId, name: d.physical })) : []),
    [snap.setup],
  );

  const refresh = useCallback(async () => {
    try {
      const r = await fetch('/hw/api/run', { cache: 'no-store' });
      if (r.status === 404) {
        setUnavailable('Run control is off. Start the dashboard with ./dashboard.sh (hardware adapter --control).');
        setRun(null);
        return;
      }
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      setRun((await r.json()) as RunState);
      setNowS(Date.now() / 1000);
      setUnavailable(null);
    } catch (e) {
      setUnavailable(`Hardware adapter not reachable (${String(e)}).`);
    }
  }, []);

  useEffect(() => {
    let stop = false;
    let t = 0;
    const loop = async () => {
      await refresh();
      if (!stop) t = window.setTimeout(loop, 1000);
    };
    void loop();
    return () => {
      stop = true;
      window.clearTimeout(t);
    };
  }, [refresh]);

  const p = run?.process;
  const active = p?.state === 'starting' || p?.state === 'running';
  const c = run?.checks;
  const armed = run?.flight.armed ?? [];
  const flyWord = run?.flyWord ?? 'FLY';
  const realReady = !real || (checklist.kill && checklist.placed && checklist.area && fly.trim().toUpperCase() === flyWord);
  const canRun = !!run && !active && !busy && markers.length > 0 && !!c?.launchAvailable && realReady;

  const toggle = (m: number) => setMarkers((xs) => (xs.includes(m) ? xs.filter((x) => x !== m) : [...xs, m]));

  const launch = async () => {
    setBusy(true);
    setErrors([]);
    const r = await post('/hw/api/run/launch', { markers, task, waveSeconds: wave, dryRun: !real, confirm: real ? fly : '' });
    setBusy(false);
    if (!r.ok) setErrors(r.errors);
    else {
      setFly('');
      setChecklist({ kill: false, placed: false, area: false });
    }
    void refresh();
  };
  const land = async () => {
    const r = await post('/hw/api/run/land');
    setErrors(r.ok ? [] : r.errors);
    void refresh();
  };
  const kill = async () => {
    if (!killArmed) {
      setKillArmed(true);
      window.clearTimeout(killTimer.current);
      killTimer.current = window.setTimeout(() => setKillArmed(false), 3000);
      return;
    }
    setKillArmed(false);
    const r = await post('/hw/api/run/kill');
    setErrors(r.ok ? [] : r.errors);
    void refresh();
  };
  const stop = async () => {
    const r = await post('/hw/api/run/stop', { force: forceStop });
    setForceStop(false);
    setErrors(r.ok ? [] : r.errors);
    if (r.needsForce) setForceStop(true);
    void refresh();
  };

  const runtime = p?.startedWall ? (p.endedWall ?? nowS) - p.startedWall : null;
  const trackerOld = c?.trackerAgeS != null && c.trackerAgeS > c.trackerMaxAgeS;

  return (
    <div className="sim-controls-inner hw-run" data-testid="hw-run">
      <h2 className="panel-title">Run on hardware</h2>
      {unavailable && <p className="form-hint warn-text" data-testid="hw-run-off">{unavailable}</p>}

      {run && (
        <>
          <ul className="run-checks">
            <li className={c?.trackerRunning ? (trackerOld ? 'warn' : 'ok') : 'bad'}>
              Camera tracker:{' '}
              {c?.trackerRunning
                ? `running ${c.trackerAgeS != null ? mmss(c.trackerAgeS) : ''}${trackerOld ? ' (restart before a real flight)' : ''}`
                : 'NOT running (./run_d455_tracker.sh)'}
            </li>
            {c && c.otherLaunchPids.length > 0 && <li className="bad">Another hardware launch runs (pid {c.otherLaunchPids.join(', ')})</li>}
            {c && c.simulationPids.length > 0 && <li className="warn">A simulation runs (blocks real flights)</li>}
            {c && !c.launchAvailable && <li className="bad">{c.launchReason}</li>}
          </ul>

          <fieldset className="run-drones" disabled={active}>
            <legend>Drones (take-off order = click order)</legend>
            {fleet.length === 0 && <span className="form-hint">No drones from hardware.yaml (Mission Setup not loaded).</span>}
            {fleet.map((d) => {
              const k = markers.indexOf(d.marker);
              return (
                <button
                  type="button"
                  key={d.marker}
                  className={`drone-pick${k >= 0 ? ' on' : ''}`}
                  aria-pressed={k >= 0}
                  onClick={() => toggle(d.marker)}
                  data-testid={`pick-m${d.marker}`}
                  title={d.name}
                >
                  m{d.marker}
                  {k >= 0 && <small> → D{k + 1}</small>}
                </button>
              );
            })}
          </fieldset>

          <div className="sim-form">
            <label className="field">
              Task
              <select value={task} onChange={(e) => setTask(e.target.value)} disabled={active} data-testid="run-task">
                {run.tasks.map((t) => (
                  <option key={t} value={t}>
                    {t}
                  </option>
                ))}
              </select>
            </label>
            <label className="field">
              Wave [s]
              <input
                type="number"
                min={run.waveRange[0]}
                max={run.waveRange[1]}
                step={1}
                value={wave}
                onChange={(e) => setWave(Number(e.target.value))}
                disabled={active}
                data-testid="run-wave"
              />
            </label>
          </div>

          <div className="seg run-mode" role="group" aria-label="Dry run or real flight">
            <button type="button" aria-pressed={!real} onClick={() => setReal(false)} disabled={active} data-testid="run-dry">
              Dry run (no arming)
            </button>
            <button type="button" aria-pressed={real} onClick={() => setReal(true)} disabled={active} data-testid="run-real">
              REAL FLIGHT
            </button>
          </div>

          {real && !active && (
            <div className="real-confirm" data-testid="real-confirm">
              <label>
                <input type="checkbox" checked={checklist.placed} onChange={(e) => setChecklist({ ...checklist, placed: e.target.checked })} />
                Drones placed at their start spots, all markers visible
              </label>
              <label>
                <input type="checkbox" checked={checklist.area} onChange={(e) => setChecklist({ ...checklist, area: e.target.checked })} />
                Flight area clear of people
              </label>
              <label>
                <input type="checkbox" checked={checklist.kill} onChange={(e) => setChecklist({ ...checklist, kill: e.target.checked })} />
                KILL ready (button below, or ./kill.sh in a terminal)
              </label>
              <label className="field">
                Type {flyWord} to enable
                <input value={fly} onChange={(e) => setFly(e.target.value)} placeholder={flyWord} data-testid="run-fly" />
              </label>
            </div>
          )}

          <div className="sim-buttons">
            <button type="button" className={`btn ${real ? 'btn-fly' : 'btn-start'}`} disabled={!canRun} onClick={() => void launch()} data-testid="btn-run">
              {real ? 'FLY' : 'Run dry run'}
            </button>
            <button
              type="button"
              className="btn btn-stop"
              disabled={!active}
              onClick={() => void stop()}
              data-testid="btn-run-stop"
              title="Stop the launch (like Ctrl+C). Refused while a drone is armed: LAND first."
            >
              {forceStop ? 'Stop anyway' : 'Stop'}
            </button>
          </div>

          <div className="sim-buttons emergency">
            <button
              type="button"
              className="btn btn-land"
              onClick={() => void land()}
              disabled={!c?.landAvailable}
              title={c?.landReason ?? 'Supervisor lands every drone (like ./operator.sh land)'}
              data-testid="btn-land"
            >
              LAND
            </button>
            <button type="button" className={`btn btn-kill${killArmed ? ' armed' : ''}`} onClick={() => void kill()} data-testid="btn-kill">
              {killArmed ? 'Click again: KILL' : 'KILL'}
            </button>
          </div>
          <p className="form-hint">KILL = ./kill.sh: motors stop, the drones fall. Use LAND first when you can.</p>

          {errors.length > 0 && (
            <ul className="form-error" role="alert" data-testid="run-errors">
              {errors.map((e) => (
                <li key={e}>{e}</li>
              ))}
            </ul>
          )}

          <section className={`proc proc-${p?.state ?? 'idle'}`} aria-live="polite">
            <div className="proc-head">
              <span className="proc-chip" data-testid="run-state">
                {STATE_LABEL[p?.state ?? 'idle']}
              </span>
              {run.request && <span className={`data-chip ${run.request.dryRun ? '' : 'data-stale'}`}>{run.request.dryRun ? 'dry run' : 'REAL FLIGHT'}</span>}
              {run.flight.phase && <span className="data-chip">phase {run.flight.phase}</span>}
              {armed.length > 0 && <span className="data-chip data-no-adapter">armed: {armed.join(', ')}</span>}
            </div>
            {p?.detail && <p className="proc-detail">{p.detail}</p>}
            <dl className="proc-facts">
              {runtime !== null && (
                <>
                  <dt>Wall time</dt>
                  <dd>{mmss(Math.max(0, runtime))}</dd>
                </>
              )}
              {p?.missionOutcome && (
                <>
                  <dt>Outcome</dt>
                  <dd>{p.missionOutcome}</dd>
                </>
              )}
              {p?.exitCode != null && (
                <>
                  <dt>Exit code</dt>
                  <dd>{p.exitCode}</dd>
                </>
              )}
            </dl>
            {p && p.consoleTail.length > 0 && (
              <details className="console" open={p.state === 'failed'}>
                <summary>Launch console (last {p.consoleTail.length} lines)</summary>
                <pre data-testid="run-console">{p.consoleTail.join('\n')}</pre>
              </details>
            )}
            {run.request?.command && (
              <details className="console">
                <summary>Command</summary>
                <pre>{run.request.command}</pre>
              </details>
            )}
            {run.actions.length > 0 && (
              <details className="console">
                <summary>Operator actions</summary>
                <pre>{run.actions.map((a) => `${new Date(a.wall * 1000).toLocaleTimeString()}  ${a.text}`).join('\n')}</pre>
              </details>
            )}
          </section>
        </>
      )}
    </div>
  );
}
