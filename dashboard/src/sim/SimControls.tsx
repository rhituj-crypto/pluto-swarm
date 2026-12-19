import { useState } from 'react';
import { formatClock } from '../format';
import { dataState, isActive, type SimClient, type SimSnapshot } from './client';
import type { LaunchOptions, ScenarioOption, StartRequest } from './protocol';

const SPEEDS = [0.25, 0.5, 1, 1.5, 2];

const STATE_LABEL: Record<string, string> = {
  idle: 'Idle',
  starting: 'Starting',
  running: 'Running',
  completed: 'Completed',
  stopped: 'Stopped',
  failed: 'Failed',
};

const DATA_LABEL: Record<string, string> = {
  'no-adapter': 'Adapter disconnected',
  idle: 'No run',
  waiting: 'Waiting for data',
  live: 'Receiving data',
  stale: 'Data stale',
  ended: 'Run ended · buffer kept',
};

function scenarioSummary(s: ScenarioOption) {
  const faults = (s.faults ?? []).map((f) => `${f.kind}${f.drone ? ` ${f.drone}` : ''}${f.t0 !== undefined ? ` @${f.t0}s` : ''}`);
  return [s.description, faults.length ? `Faults: ${faults.join(', ')} (s after MISSION_START)` : null].filter(Boolean).join(' · ');
}

interface Props {
  client: SimClient;
  snap: SimSnapshot;
  options: LaunchOptions;
}

export function SimControls({ client, snap, options }: Props) {
  const d = options.defaults;
  const [form, setForm] = useState<StartRequest>({
    formation: d.formation,
    drones: d.drones,
    waveSeconds: d.waveSeconds,
    seed: d.seed,
    speed: d.speed,
    scenario: d.scenario,
  });
  const [errors, setErrors] = useState<string[]>([]);
  const [warnings, setWarnings] = useState<string[]>([]);
  const [busy, setBusy] = useState(false);

  const p = snap.process;
  const active = isActive(p);
  const adapter = snap.adapter;
  const connected = snap.connection === 'open';
  const canStart = connected && !!adapter?.launchAvailable && !active && !busy;
  const ds = dataState(snap);
  const scenario = options.scenarios.find((s) => s.name === form.scenario) ?? null;
  const set = (patch: Partial<StartRequest>) => setForm((f) => ({ ...f, ...patch }));

  const pickScenario = (name: string) => {
    const s = options.scenarios.find((x) => x.name === name);
    if (!s) return set({ scenario: null });
    // pre-fill from the scenario's reference settings (the adapter warns if they are changed)
    set({
      scenario: s.name,
      drones: s.drones ?? form.drones,
      formation: s.task && options.formations.includes(s.task) ? s.task : form.formation,
      waveSeconds: s.waveSeconds ?? form.waveSeconds,
      seed: s.seed ?? form.seed,
    });
  };

  const start = async () => {
    setBusy(true);
    setErrors([]);
    const r = await client.startRun(form);
    setErrors(r.errors);
    setWarnings(r.warnings);
    setBusy(false);
  };
  const stop = async () => {
    setBusy(true);
    const r = await client.stopRun();
    setErrors(r.errors);
    setBusy(false);
  };

  // wall clock of the adapter (heartbeat), so no browser clock is read during render
  const nowWall = p?.endedWall ?? snap.heartbeat?.wall ?? null;
  const runtime = p?.startedWall && nowWall ? Math.max(0, nowWall - p.startedWall) : null;

  return (
    <div className="sim-controls-inner">
      <h2 className="panel-title">Simulation</h2>

      <div className={`adapter-line conn-${snap.connection}`} data-testid="adapter-line">
        <span className="conn-dot" aria-hidden />
        {connected
          ? adapter?.feed === 'test'
            ? 'Adapter: synthetic test feed (no ROS)'
            : `Adapter: ROS 2 domain ${adapter?.domainId ?? '?'}${adapter?.localhostOnly ? ' · localhost' : ''}`
          : snap.connection === 'connecting'
            ? 'Connecting to the adapter…'
            : 'Adapter not reachable · retrying'}
      </div>
      {connected && adapter && !adapter.launchAvailable && (
        <p className="form-error" role="alert">
          Launch unavailable: {adapter.launchReason ?? 'unknown reason'}
        </p>
      )}
      {!connected && (
        <p className="form-hint">
          Start it with <code>python3 dashboard/adapter/run_adapter.py</code> (see dashboard/README.md).
        </p>
      )}

      <form
        className="sim-form"
        noValidate
        onSubmit={(e) => {
          e.preventDefault();
          if (canStart) void start();
        }}
      >
        <label className="field field-wide">
          <span>Scenario</span>
          <select value={form.scenario ?? ''} onChange={(e) => pickScenario(e.target.value)} disabled={active} data-testid="f-scenario">
            <option value="">None (nominal)</option>
            {options.scenarios.map((s) => (
              <option key={s.name} value={s.name} disabled={!s.valid} title={s.valid ? s.description : s.problems.join('; ')}>
                {s.name}
                {s.valid ? '' : ' (invalid)'}
              </option>
            ))}
          </select>
        </label>
        {scenario && <p className="form-hint scenario-desc">{scenarioSummary(scenario)}</p>}
        <label className="field">
          <span>Formation</span>
          <select value={form.formation} onChange={(e) => set({ formation: e.target.value })} disabled={active} data-testid="f-formation">
            {options.formations.map((f) => (
              <option key={f} value={f}>
                {f}
              </option>
            ))}
          </select>
        </label>
        <label className="field">
          <span>Drones</span>
          <input
            type="number"
            min={options.drones.min}
            max={options.drones.max}
            value={form.drones}
            onChange={(e) => set({ drones: Number(e.target.value) })}
            disabled={active}
            data-testid="f-drones"
          />
        </label>
        <label className="field">
          <span>Wave (s)</span>
          <input
            type="number"
            min={options.waveSeconds.min}
            max={options.waveSeconds.max}
            step={1}
            value={form.waveSeconds}
            onChange={(e) => set({ waveSeconds: Number(e.target.value) })}
            disabled={active}
            data-testid="f-wave"
          />
        </label>
        <label className="field">
          <span>Seed</span>
          <input
            type="number"
            min={0}
            max={options.seedMax}
            value={form.seed}
            onChange={(e) => set({ seed: Number(e.target.value) })}
            disabled={active}
            data-testid="f-seed"
          />
        </label>
        <label className="field">
          <span>Speed</span>
          <select value={form.speed} onChange={(e) => set({ speed: e.target.value })} disabled={active} data-testid="f-speed">
            {SPEEDS.filter((v) => v >= options.speed.min && v <= options.speed.max).map((v) => (
              <option key={v} value={`${v}x`}>
                {v}× real time
              </option>
            ))}
          </select>
        </label>
        <div className="sim-buttons">
          <button type="submit" className="btn btn-start" disabled={!canStart} data-testid="btn-start">
            Start
          </button>
          <button type="button" className="btn btn-stop" disabled={!active || busy} onClick={() => void stop()} data-testid="btn-stop">
            Stop
          </button>
        </div>
      </form>
      {errors.length > 0 && (
        <ul className="form-error" role="alert" data-testid="start-errors">
          {errors.map((e) => (
            <li key={e}>{e}</li>
          ))}
        </ul>
      )}
      {warnings.length > 0 && (
        <ul className="form-warn">
          {warnings.map((w) => (
            <li key={w}>{w}</li>
          ))}
        </ul>
      )}

      <section className={`proc proc-${p?.state ?? 'idle'}`} aria-live="polite">
        <div className="proc-head">
          <span className="proc-chip" data-testid="proc-state">
            {STATE_LABEL[p?.state ?? 'idle']}
          </span>
          <span className={`data-chip data-${ds}`} data-testid="data-state">
            {DATA_LABEL[ds]}
            {ds === 'stale' && snap.heartbeat?.rosAgeS != null ? ` · ${snap.heartbeat.rosAgeS.toFixed(0)} s` : ''}
          </span>
        </div>
        {p?.detail && (
          <p className="proc-detail" data-testid="proc-detail">
            {p.detail}
          </p>
        )}
        <dl className="proc-facts">
          {p?.runId && (
            <>
              <dt>Run</dt>
              <dd className="mono">{p.runId}</dd>
            </>
          )}
          {runtime !== null && (
            <>
              <dt>Wall time</dt>
              <dd>{formatClock(runtime)}</dd>
            </>
          )}
          {p?.missionOutcome && (
            <>
              <dt>Outcome</dt>
              <dd>{p.missionOutcome}</dd>
            </>
          )}
          {p?.exitCode !== null && p?.exitCode !== undefined && (
            <>
              <dt>Exit code</dt>
              <dd>{p.exitCode}</dd>
            </>
          )}
          {snap.run && (
            <>
              <dt>Params</dt>
              <dd className="mono">{snap.run.effective.paramsFile}</dd>
              <dt>Physics</dt>
              <dd>{snap.run.effective.physics}</dd>
              <dt>Logs</dt>
              <dd className="mono">{snap.run.runDir}</dd>
            </>
          )}
        </dl>
        {p && p.consoleTail.length > 0 && (
          <details className="console" open={p.state === 'failed'}>
            <summary>Launch console (last {p.consoleTail.length} lines)</summary>
            <pre data-testid="console-tail">{p.consoleTail.join('\n')}</pre>
          </details>
        )}
        {snap.run?.command && (
          <details className="console">
            <summary>Command</summary>
            <pre>{snap.run.command}</pre>
          </details>
        )}
      </section>
    </div>
  );
}
