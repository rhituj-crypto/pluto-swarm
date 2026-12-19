import { rms } from './analysis';
import type { DerivedRun } from './fromLiveStore';
import type { ProcessSnapshot } from './protocol';
import type { RunStore } from './store';
import type { TelemetryModel } from '../telemetry/model';
import { droneColor } from '../theme';

const cm = (v: number | null | undefined) => (v === null || v === undefined || !Number.isFinite(v) ? '—' : (v * 100).toFixed(1));

interface Props {
  store: RunStore;
  model: TelemetryModel;
  derived: DerivedRun;
  process: ProcessSnapshot | null;
}

/**
 * Two different errors, never mixed:
 *  tracking   = ground truth vs command (how well the drone followed the reference)
 *  estimation = estimate vs ground truth (how well the estimator knew where the drone was)
 * Dashboard values are RMS over the streamed (decimated, ~25 Hz) samples, time-aligned on ROS stamps.
 * The simulator's own /swarm/metrics values are shown next to them as reported.
 */
export function RunSummary({ store, model, derived, process }: Props) {
  const ids = model.droneIds;
  const waves = model.phases.filter((p) => p.phase === 'WAVE');
  const w0 = waves.length ? waves[0]!.t0 : null;
  const w1 = waves.length ? waves[waves.length - 1]!.t1 : null;
  const metrics = store.metrics.length ? store.metrics[store.metrics.length - 1]! : null;
  const plant = store.plant.length ? store.plant[store.plant.length - 1]!.v : null;
  let minSep: number | null = null;
  for (const m of store.metrics) {
    const v = m.v.minSeparationM;
    if (v !== null && v !== undefined && (minSep === null || v < minSep)) minSep = v;
  }
  const outcome = process?.runId === store.runId ? process.missionOutcome : null;
  const lastMission = store.mission.length ? store.mission[store.mission.length - 1]!.v : null;
  const sentLost =
    plant?.rcPacketsSent != null ? `${plant.rcPacketsLost ?? 0} / ${plant.rcPacketsSent}` : '—';

  return (
    <div className="run-summary" data-testid="run-summary">
      <h3>Run summary</h3>
      <div className="summary-facts">
        <div>
          <span>Outcome</span>
          <strong data-testid="sum-outcome">{outcome ?? lastMission?.outcome ?? '—'}</strong>
        </div>
        <div>
          <span>Closest separation (truth)</span>
          <strong data-testid="sum-minsep">{minSep === null ? '—' : `${minSep.toFixed(2)} m`}</strong>
        </div>
        <div>
          <span>Tracking RMSE (sim metrics)</span>
          <strong>{cm(metrics?.v.trackingRmseM)} cm</strong>
        </div>
        <div>
          <span>Estimator RMSE (sim metrics)</span>
          <strong>{cm(metrics?.v.gcsRmseM)} cm</strong>
        </div>
        <div>
          <span>Achieved real-time factor</span>
          <strong>{plant?.achievedRtf != null ? `${plant.achievedRtf.toFixed(2)}×` : '—'}</strong>
        </div>
        <div>
          <span>RC packets lost / sent</span>
          <strong>{sentLost}</strong>
        </div>
      </div>
      <table className="summary-table">
        <thead>
          <tr>
            <th scope="col">Drone</th>
            <th scope="col" title="Ground truth vs command, 3D, whole run where a command exists">
              Tracking RMS
            </th>
            <th scope="col" title="Ground truth vs command, 3D, during WAVE">
              Tracking RMS · wave
            </th>
            <th scope="col" title="Ground truth vs command, horizontal, during WAVE (or whole run)">
              XY · wave
            </th>
            <th scope="col" title="Estimate vs ground truth, 3D, whole run">
              Estimation RMS
            </th>
            <th scope="col" title="Largest estimate vs ground truth error">
              Estimation max
            </th>
          </tr>
          <tr className="units">
            <th />
            <th>cm</th>
            <th>cm</th>
            <th>cm</th>
            <th>cm</th>
            <th>cm</th>
          </tr>
        </thead>
        <tbody>
          {ids.map((id, i) => {
            const tr = derived.tracking[id]!;
            const es = derived.estimation[id]!;
            const all = rms(tr.t, tr.d3);
            const wave = w0 === null ? null : rms(tr.t, tr.d3, w0, w1!);
            const xy = w0 === null ? rms(tr.t, tr.xy) : rms(tr.t, tr.xy, w0, w1!);
            const est = rms(es.t, es.d3);
            return (
              <tr key={id} data-drone={id}>
                <th scope="row">
                  <span className="tt-swatch" style={{ background: droneColor(i) }} /> {id}
                </th>
                <td>{cm(all.rms)}</td>
                <td>{cm(wave?.rms)}</td>
                <td>{cm(xy.rms)}</td>
                <td>{cm(est.rms)}</td>
                <td>{cm(est.max)}</td>
              </tr>
            );
          })}
        </tbody>
      </table>
      <p className="summary-note">
        Tracking = ground truth vs command; estimation = estimate vs ground truth. Table: this dashboard, from the streamed
        samples (~25 Hz), aligned on ROS stamps{w0 === null ? '; no WAVE phase yet' : ''}. Top row: the simulator&apos;s
        /swarm/metrics and /swarm/plant_status as reported (newest value; closest separation = smallest reported).
      </p>
    </div>
  );
}
