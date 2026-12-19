import { useRef } from 'react';
import { formatClock } from '../format';
import { useClock, useClockState } from '../playback/hooks';
import type { TelemetryModel } from '../telemetry/model';
import { droneColor } from '../theme';

/** Phases as bands, events as markers (drone colour + severity), on the same time axis as the charts. Click to jump. */
export function MissionTimeline({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const { t } = useClockState();
  const box = useRef<HTMLDivElement>(null);
  const t0 = model.tStart;
  const span = Math.max(1e-6, model.tEnd - t0);
  const pct = (v: number) => `${Math.min(100, Math.max(0, ((v - t0) / span) * 100))}%`;
  const seekAt = (clientX: number) => {
    const r = box.current?.getBoundingClientRect();
    if (!r) return;
    clock.seek(t0 + ((clientX - r.left) / r.width) * span);
  };
  const shown = model.events.filter((e) => e.code !== 'PHASE');

  return (
    <div className="timeline" aria-label="Mission timeline">
      <span className="timeline-label">Mission</span>
      <div className="timeline-track" ref={box} onClick={(e) => seekAt(e.clientX)} data-testid="timeline">
        {model.phases.map((p, i) => (
          <div
            key={`${p.t0}-${i}`}
            className={`tl-phase ph-${p.phase.toLowerCase()}`}
            style={{ left: pct(p.t0), width: `calc(${pct(p.t1)} - ${pct(p.t0)})` }}
            title={`${p.phase} ${formatClock(p.t0)}–${formatClock(p.t1)}`}
            data-phase={p.phase}
          >
            <span>{p.phase.replace('_', ' ')}</span>
          </div>
        ))}
        {shown.map((e, i) => {
          const di = e.droneId ? model.droneIds.indexOf(e.droneId) : -1;
          return (
            <button
              key={`${e.t}-${e.code}-${i}`}
              type="button"
              className={`tl-event sev-${e.severity}`}
              style={{ left: pct(e.t), ...(di >= 0 ? ({ '--drone': droneColor(di) } as React.CSSProperties) : {}) }}
              title={`${formatClock(e.t)} ${e.message}`}
              aria-label={`${formatClock(e.t)} ${e.message}`}
              data-code={e.code}
              onClick={(ev) => {
                ev.stopPropagation();
                clock.seek(e.t);
              }}
            >
              {di >= 0 && <span className="tl-drone" aria-hidden />}
            </button>
          );
        })}
        <div className="tl-cursor" style={{ left: pct(t) }} aria-hidden />
      </div>
    </div>
  );
}

/** Full event list of the run (newest last), click to jump. */
export function EventLog({ model }: { model: TelemetryModel }) {
  const clock = useClock();
  const { t } = useClockState();
  return (
    <div className="event-log">
      <h3>Mission log</h3>
      <ol data-testid="event-log">
        {model.events.map((e, i) => {
          const di = e.droneId ? model.droneIds.indexOf(e.droneId) : -1;
          return (
            <li key={`${e.t}-${i}`} className={`${e.severity}${e.t > t + 1e-6 ? ' is-future' : ''}`}>
              <button type="button" onClick={() => clock.seek(e.t)}>
                <span className="event-time">{formatClock(e.t)}</span>
                {di >= 0 && <span className="ev-drone" style={{ background: droneColor(di) }} aria-hidden />}
                <span className="event-code">{e.code}</span>
                <span className="event-msg">{e.message}</span>
              </button>
            </li>
          );
        })}
        {model.events.length === 0 && <li className="events-empty">No events yet</li>}
      </ol>
    </div>
  );
}
