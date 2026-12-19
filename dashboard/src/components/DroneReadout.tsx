import { formatClock } from '../format';
import { useClock, useClockState } from '../playback/hooks';
import type { ReadoutRow, TelemetryModel } from '../telemetry/model';
import { droneColor } from '../theme';

interface Props {
  model: TelemetryModel;
  selectedId: string;
  onSelect: (id: string) => void;
  /** How many recent events to list. */
  recentEvents?: number;
}

function Row({ label, value, unit, warn, testId }: ReadoutRow) {
  return (
    <div className={`readout-row${warn ? ' is-warn' : ''}`} data-testid={testId}>
      <dt>{label}</dt>
      <dd>
        <span className="readout-value">{value}</span>
        <span className="readout-unit">{unit}</span>
        {warn && (
          <span className="readout-flag" title={warn}>
            <svg viewBox="0 0 12 12" width="11" height="11" aria-hidden>
              <path d="M6 1 11 10.5H1z" fill="currentColor" />
            </svg>
            <span className="visually-hidden">{warn}</span>
          </span>
        )}
      </dd>
    </div>
  );
}

export function DroneReadout({ model, selectedId, onSelect, recentEvents = 3 }: Props) {
  const { t } = useClockState();
  const clock = useClock();
  const idx = model.droneIds.indexOf(selectedId);
  const recent = model.events.filter((e) => e.t <= t + 1e-6).slice(-recentEvents).reverse();
  const rows = model.readout(selectedId, t);

  return (
    <aside className="readout" aria-label="Selected drone readout">
      <label className="drone-select" style={{ '--drone': droneColor(idx) } as React.CSSProperties}>
        <span className="drone-swatch" aria-hidden />
        <span className="visually-hidden">Selected drone</span>
        <select value={selectedId} onChange={(e) => onSelect(e.target.value)} data-testid="drone-select">
          {model.droneIds.map((id) => (
            <option key={id} value={id}>
              {id}
            </option>
          ))}
        </select>
      </label>
      <dl className="readout-list" data-testid="readout">
        <Row label="Phase" value={model.phaseAt(t).replace('_', ' ')} unit="" />
        {rows.map((r) => (
          <Row key={r.label} {...r} />
        ))}
      </dl>
      <div className="events">
        <h3>Events</h3>
        <ol>
          {recent.map((e, i) => (
            <li key={`${e.t}-${i}`} className={e.severity}>
              <button type="button" onClick={() => clock.seek(e.t)} title={`${e.message} (jump to ${formatClock(e.t)})`}>
                <span className="event-time">{formatClock(e.t)}</span>
                <span className="event-msg">
                  {e.severity !== 'info' && <span className="event-sev">{e.severity === 'fault' ? 'Fault' : 'Warning'} · </span>}
                  {e.message}
                </span>
              </button>
            </li>
          ))}
          {recent.length === 0 && <li className="events-empty">No events yet</li>}
        </ol>
      </div>
    </aside>
  );
}
