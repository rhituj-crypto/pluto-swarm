import { useEffect, useMemo } from 'react';
import { ArenaView } from '../components/arena/ArenaView';
import { CameraInset } from '../components/CameraInset';
import { TelemetryCharts } from '../components/charts/TelemetryCharts';
import { DroneReadout } from '../components/DroneReadout';
import { PlaybackBar } from '../components/PlaybackBar';
import type { PlaybackClock } from '../playback/clock';
import { dataState, STALE_S, type SimClient, type SimSnapshot } from './client';
import { derive, modelFromLiveStore, sourceInfo } from './fromLiveStore';
import { EventLog, MissionTimeline } from './MissionTimeline';
import { RunSummary } from './RunSummary';
import { SimControls } from './SimControls';

interface Props {
  client: SimClient;
  snap: SimSnapshot;
  clock: PlaybackClock;
  selectedId: string;
  onSelect: (id: string) => void;
}

function StatusOverlay({ snap }: { snap: SimSnapshot }) {
  const ds = dataState(snap);
  if (ds === 'live' || ds === 'ended') return null;
  const text: Record<string, [string, string]> = {
    'no-adapter': ['Adapter disconnected', 'Reconnecting… the buffered run stays on screen.'],
    idle: ['No simulation running', 'Choose settings and press Start.'],
    waiting: [
      'Waiting for simulator data',
      'The launch is starting (the first start calibrates the camera for about 2 minutes).',
    ],
    stale: ['Data stale', `No new message for more than ${STALE_S} s. The simulator may be paused, busy or stopped.`],
  };
  const [title, body] = text[ds]!;
  return (
    <div className={`arena-status st-${ds}`} role="status" data-testid="arena-status">
      <strong>{title}</strong>
      <span>{body}</span>
    </div>
  );
}

export function SimulationView({ client, snap, clock, selectedId, onSelect }: Props) {
  const { store, run, adapter } = snap;
  const version = store?.version ?? -1;

  const built = useMemo(() => {
    if (!store || !run) return null;
    const derived = derive(store);
    return { derived, model: modelFromLiveStore(store, run, adapter, derived) };
    // `version` changes whenever the mutable run buffer grows
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [store, run, adapter, version]);

  // A new run: empty axis, follow live. More data: extend the axis.
  useEffect(() => {
    clock.reset(true);
  }, [clock, store]);
  useEffect(() => {
    if (store) clock.setDuration(store.latest);
  }, [clock, store, version]);

  const ids = built?.model.droneIds ?? [];
  const sel = ids.includes(selectedId) ? selectedId : (ids[0] ?? selectedId);
  const source = sourceInfo(adapter);

  return (
    <main className="sim">
      <aside className="panel sim-controls" aria-label="Simulation controls">
        {snap.options ? (
          <SimControls client={client} snap={snap} options={snap.options} />
        ) : (
          <div className="sim-controls-inner">
            <h2 className="panel-title">Simulation</h2>
            <p className="form-hint" data-testid="adapter-line">
              {snap.connection === 'open' ? 'Loading options…' : 'Adapter not reachable · retrying.'} Start the adapter with{' '}
              <code>python3 dashboard/adapter/run_adapter.py</code> (see dashboard/README.md).
            </p>
          </div>
        )}
      </aside>
      <div className="sim-main">
        <section className="panel arena-panel" aria-label="3D arena">
          {built ? (
            <ArenaView
              model={built.model}
              selectedId={sel}
              onSelect={onSelect}
              bodyLabel="Drone at ground truth"
              ghostLabel="Estimate"
              ribbonLabel="Planned wave (commanded positions)"
            >
              <StatusOverlay snap={snap} />
            </ArenaView>
          ) : (
            <div className="arena arena-empty">
              <StatusOverlay snap={snap} />
            </div>
          )}
          <div className={`source-banner src-${source.kind}`} role="note" title={source.detail}>
            <span className="source-dot" aria-hidden />
            <strong data-testid="sim-source">{source.label}</strong>
            {run && (
              <span>
                · {run.config.formation} · {run.config.drones} drones · seed {run.config.seed}
                {run.config.scenario ? ` · ${run.config.scenario}` : ''}
              </span>
            )}
          </div>
          {run && (
            <CameraInset
              meta={{ camera: { model: 'Simulated camera', heightM: run.effective.cameraHeightM }, perception: 'RGB-D' }}
              note="Camera frames are not streamed to the dashboard."
            />
          )}
        </section>
        {built && store && (
          <>
            <section className="panel playback-panel">
              <PlaybackBar events={built.model.events} streaming tStart={0} />
              <MissionTimeline model={built.model} />
            </section>
            <section className="panel telemetry-panel" aria-labelledby="sim-telemetry-title">
              <h2 id="sim-telemetry-title" className="panel-title">
                Telemetry
              </h2>
              <div className="telemetry-grid">
                <DroneReadout model={built.model} selectedId={sel} onSelect={onSelect} recentEvents={4} />
                <TelemetryCharts
                  model={built.model}
                  selectedId={sel}
                  onSelect={onSelect}
                  label="Altitude (truth, command, estimate), XY tracking error, RC transport delay and camera observation age"
                />
              </div>
            </section>
            <section className="panel summary-panel">
              <RunSummary store={store} model={built.model} derived={built.derived} process={snap.process} />
              <EventLog model={built.model} />
            </section>
          </>
        )}
      </div>
    </main>
  );
}
