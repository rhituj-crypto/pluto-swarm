import type { MissionEvent } from '../data/types';
import { formatClock } from '../format';
import { useClock, useClockState } from '../playback/hooks';

const RATES = [0.5, 1, 2, 4];

interface Props {
  events: MissionEvent[];
  /** Streamed data: show live-follow state and a way back to live while browsing the buffer. */
  streaming?: boolean;
  /** Start of the time axis [s] (streamed data can start at 0 too). */
  tStart?: number;
}

export function PlaybackBar({ events, streaming = false, tStart = 0 }: Props) {
  const clock = useClock();
  const { t, playing, rate, duration, live } = useClockState();
  const marks = events.filter((e) => e.phase || e.severity !== 'info');
  const span = Math.max(1e-6, duration - tStart);
  const pct = (v: number) => `${Math.min(100, Math.max(0, ((v - tStart) / span) * 100))}%`;
  const browsing = streaming && !live;

  return (
    <div className={`playback${browsing ? ' is-browsing' : ''}`} role="group" aria-label={streaming ? 'Telemetry time' : 'Preview playback'}>
      <button
        type="button"
        className="play-btn"
        onClick={clock.toggle}
        disabled={streaming && live}
        aria-label={playing ? 'Pause' : 'Play'}
        title={streaming && live ? 'Following live data' : playing ? 'Pause (Space)' : 'Play (Space)'}
      >
        {playing ? (
          <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden>
            <rect x="3" y="2" width="3.5" height="12" rx="1" fill="currentColor" />
            <rect x="9.5" y="2" width="3.5" height="12" rx="1" fill="currentColor" />
          </svg>
        ) : (
          <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden>
            <path d="M4 2.5v11l9-5.5z" fill="currentColor" />
          </svg>
        )}
      </button>
      <span className="playback-time" aria-live="off">
        <span data-testid="playback-time">{formatClock(t)}</span> / {formatClock(duration)}
      </span>
      <div className="scrubber">
        <div className="scrubber-track" aria-hidden>
          <div className="scrubber-fill" style={{ width: pct(t) }} />
          {marks.map((e, i) => (
            <span key={i} className={`scrubber-mark ${e.severity}`} style={{ left: pct(e.t) }} />
          ))}
        </div>
        <input
          type="range"
          min={tStart}
          max={Math.max(tStart, duration)}
          step={0.05}
          value={t}
          aria-label={streaming ? 'Browse buffered telemetry' : 'Preview time'}
          aria-valuetext={`${formatClock(t)} of ${formatClock(duration)}`}
          onChange={(e) => clock.seek(Number(e.target.value))}
        />
      </div>
      {streaming && (
        <>
          {browsing && (
            <span className="browse-note" role="status" data-testid="browse-note">
              Browsing buffered telemetry · {formatClock(duration - t)} behind live
            </span>
          )}
          <button
            type="button"
            className={`live-btn${live ? ' is-live' : ''}`}
            onClick={clock.goLive}
            aria-pressed={live}
            data-testid="live-btn"
            title={live ? 'Following the newest sample' : 'Return to the newest sample and keep following it'}
          >
            <span className="live-dot" aria-hidden />
            {live ? 'Live' : 'Return to live'}
          </button>
        </>
      )}
      <label className="rate">
        <span className="visually-hidden">Playback speed</span>
        <select value={rate} onChange={(e) => clock.setRate(Number(e.target.value))} disabled={streaming && live}>
          {RATES.map((r) => (
            <option key={r} value={r}>
              {r}×
            </option>
          ))}
        </select>
      </label>
    </div>
  );
}
