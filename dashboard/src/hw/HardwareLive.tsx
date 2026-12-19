import { useEffect, useMemo, useState } from 'react';
import { ArenaView } from '../components/arena/ArenaView';
import { TelemetryCharts } from '../components/charts/TelemetryCharts';
import { DroneReadout } from '../components/DroneReadout';
import { PlaybackBar } from '../components/PlaybackBar';
import type { PlaybackClock } from '../playback/clock';
import { EventLog, MissionTimeline } from '../sim/MissionTimeline';
import { HW_STALE_S, hwDataState, hwSourceInfo, type HwSnapshot } from './client';
import { deriveHw, modelFromHw, type HwModelOptions } from './model';

interface Props {
  snap: HwSnapshot;
  clock: PlaybackClock;
  selectedId: string;
  onSelect: (id: string) => void;
}

function StatusOverlay({ snap }: { snap: HwSnapshot }) {
  const ds = hwDataState(snap);
  if (ds === 'live') return null;
  const text: Record<string, [string, string]> = {
    'no-adapter': ['Hardware adapter not connected', 'Start the dashboard with ./dashboard.sh. Reconnecting…'],
    'no-ros': ['No ROS connection', snap.adapter?.rosReason ?? ''],
    waiting: ['Waiting for hardware data', `No drone telemetry or estimate yet on ROS_DOMAIN_ID ${snap.adapter?.domainId ?? '?'}. Press Run (dry run) in the panel on the left.`],
    stale: ['Data stale', `No drone telemetry or estimate for more than ${HW_STALE_S} s. The stack may be stopped.`],
  };
  const [title, body] = text[ds]!;
  return (
    <div className={`arena-status st-${ds}`} role="status" data-testid="arena-status">
      <strong>{title}</strong>
      <span>{body}</span>
    </div>
  );
}

/** Live hardware telemetry (or the labelled fixture) on the shared arena / charts / readout. */
export function HardwareLive({ snap, clock, selectedId, onSelect }: Props) {
  const { store, status, setup } = snap;
  const [focus, setFocus] = useState<'fleet' | 'one'>('fleet');
  const version = store.version;
  const source = hwSourceInfo(snap);
  const s = setup && setup.ok ? setup : null;

  const identity = useMemo(() => {
    const out: HwModelOptions['identity'] = {};
    const sess = Object.fromEntries((s?.selection.session ?? []).map((x) => [x.runId, x]));
    for (const id of ['D1', 'D2', 'D3', 'D4']) {
      const seen = status?.markers[id];
      const mk = seen ?? sess[id]?.markerId;
      const ph = mk === undefined ? undefined : s?.drones.find((d) => d.markerId === mk)?.physical;
      out[id] = {
        marker: mk === undefined ? '?' : `${mk}${seen === undefined ? ' (from launch args)' : ''}`,
        physical: ph ?? '?',
        certain: seen !== undefined,
      };
    }
    return out;
  }, [status?.markers, s]);

  const built = useMemo(() => {
    const derived = deriveHw(store);
    const ar = s?.effective.arena;
    const model = modelFromHw(store, derived, {
      source,
      timeLabel: 'System time since the first sample (min:s)',
      arena: { halfXM: (ar?.sizeX ?? 3) / 2, halfYM: (ar?.sizeY ?? 3) / 2 },
      geofence: ar?.geofence?.halfX ? { halfXM: ar.geofence.halfX, halfYM: ar.geofence.halfY ?? ar.geofence.halfX } : undefined,
      task: status?.status.mission?.task ?? s?.effective.task ?? null,
      focus,
      selectedId,
      holdS: 0.5,
      dryRun: status?.dryRun ?? null,
      liftoff: status?.liftoff ?? {},
      atAltitude: status?.atAltitude ?? null,
      identity,
    });
    return { derived, model };
    // `version` changes whenever the mutable buffer grows
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [store, version, s, status, focus, selectedId, identity, source.kind, source.label]);

  useEffect(() => {
    clock.reset(true);
  }, [clock, store]);
  useEffect(() => {
    clock.setDuration(store.latest);
  }, [clock, store, version]);

  const ids = built.model.droneIds;
  const sel = ids.includes(selectedId) ? selectedId : (ids[0] ?? selectedId);

  return (
    <div className="hw-live">
      <section className="panel arena-panel" aria-label="3D arena">
        <ArenaView model={built.model} selectedId={sel} onSelect={onSelect} bodyLabel="Drone at its estimate" ghostLabel="Commanded target" ribbonLabel="Commanded positions">
          <StatusOverlay snap={snap} />
        </ArenaView>
        <div className={`source-banner src-${source.kind}`} role="note" title={source.detail}>
          <span className="source-dot" aria-hidden />
          <strong data-testid="hw-source">{source.label}</strong>
          <span>· {snap.adapter?.control ? 'run control on' : 'read-only'} · {status?.status.mission?.phase ?? 'no mission status'}</span>
        </div>
      </section>
      <section className="panel playback-panel">
        <div className="focus-switch" role="group" aria-label="Drones shown">
          <button type="button" aria-pressed={focus === 'fleet'} onClick={() => setFocus('fleet')} data-testid="focus-fleet">Whole fleet</button>
          <button type="button" aria-pressed={focus === 'one'} onClick={() => setFocus('one')} data-testid="focus-one">Only {sel}</button>
        </div>
        <PlaybackBar events={built.model.events} streaming tStart={0} />
        <MissionTimeline model={built.model} />
      </section>
      <section className="panel telemetry-panel" aria-labelledby="hw-telemetry-title">
        <h2 id="hw-telemetry-title" className="panel-title">Telemetry</h2>
        <div className="telemetry-grid">
          <DroneReadout model={built.model} selectedId={sel} onSelect={onSelect} recentEvents={4} />
          <TelemetryCharts model={built.model} selectedId={sel} onSelect={onSelect} label="Altitude (estimate, command), XY tracking error, battery, throttle sent and link RTT" />
        </div>
      </section>
      <section className="panel summary-panel">
        <EventLog model={built.model} />
      </section>
    </div>
  );
}
