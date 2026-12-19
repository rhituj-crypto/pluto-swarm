import { useMemo } from 'react';
import { ArenaView } from '../components/arena/ArenaView';
import { CameraInset } from '../components/CameraInset';
import { TelemetryCharts } from '../components/charts/TelemetryCharts';
import { DroneReadout } from '../components/DroneReadout';
import { PlaybackBar } from '../components/PlaybackBar';
import type { MissionRecording } from '../data/types';
import type { HwSnapshot } from '../hw/client';
import { HardwareLive } from '../hw/HardwareLive';
import { HwRunPanel } from '../hw/HwRunPanel';
import type { PlaybackClock } from '../playback/clock';
import { modelFromRecording } from '../telemetry/fromRecording';

export type LiveMode = 'hardware' | 'sample';

interface Props {
  rec: MissionRecording;
  selectedId: string;
  onSelect: (id: string) => void;
  mode: LiveMode;
  onMode: (m: LiveMode) => void;
  hwSnap: HwSnapshot;
  hwClock: PlaybackClock;
}

function SamplePreview({ rec, selectedId, onSelect }: Pick<Props, 'rec' | 'selectedId' | 'onSelect'>) {
  const model = useMemo(() => modelFromRecording(rec), [rec]);
  return (
    <>
      <section className="panel arena-panel" aria-label="3D arena">
        <ArenaView model={model} selectedId={selectedId} onSelect={onSelect} />
        <div className="source-banner" role="note">
          <span className="source-dot" aria-hidden />
          <strong>{rec.meta.source.label}</strong>
          <span>· preview playback, not a live flight</span>
        </div>
        <CameraInset meta={rec.meta} />
      </section>
      <section className="panel playback-panel">
        <PlaybackBar events={rec.events} />
      </section>
      <section className="panel telemetry-panel" aria-labelledby="telemetry-title">
        <h2 id="telemetry-title" className="panel-title">
          Telemetry
        </h2>
        <div className="telemetry-grid">
          <DroneReadout model={model} selectedId={selectedId} onSelect={onSelect} />
          <TelemetryCharts
            model={model}
            selectedId={selectedId}
            onSelect={onSelect}
            label="Altitude, XY error, link RTT and observation age for all drones over the mission"
          />
        </div>
      </section>
    </>
  );
}

export function LiveDemo({ rec, selectedId, onSelect, mode, onMode, hwSnap, hwClock }: Props) {
  return (
    <main className="live">
      <div className="mode-switch" role="group" aria-label="Live Demo data">
        <button type="button" aria-pressed={mode === 'hardware'} onClick={() => onMode('hardware')} data-testid="mode-hardware">
          Hardware
        </button>
        <button type="button" aria-pressed={mode === 'sample'} onClick={() => onMode('sample')} data-testid="mode-sample">
          Sample preview
        </button>
      </div>
      {mode === 'sample' ? (
        <SamplePreview rec={rec} selectedId={selectedId} onSelect={onSelect} />
      ) : (
        <div className="hw-with-run">
          <aside className="panel sim-controls" aria-label="Run on hardware">
            <HwRunPanel snap={hwSnap} />
          </aside>
          <HardwareLive snap={hwSnap} clock={hwClock} selectedId={selectedId} onSelect={onSelect} />
        </div>
      )}
    </main>
  );
}
