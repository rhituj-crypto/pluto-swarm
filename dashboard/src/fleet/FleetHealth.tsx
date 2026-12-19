import { useEffect, useState } from 'react';
import { getJson } from '../hw/client';
import { replayHref, STATUS_LABEL, type FleetHealthData, type HealthDrone, type HealthMetric, type HealthStatus } from './types';

/**
 * Fleet Health (Previous Flights): each PHYSICAL drone against its OWN flight history, offline.
 * Aircraft health (hover effort vs calibration, battery drop, take-off response) is shown apart from link and
 * tracking trends. Every Watch names the metric, the baseline and the flights that triggered it, each linked to
 * its replay at the evidence time.
 */
const ICON: Record<HealthStatus, string> = { typical: '●', watch: '▲', insufficient: '◌' };

function Chip({ s, testId }: { s: HealthStatus; testId?: string }) {
  return (
    <span className={`hchip h-${s}`} data-testid={testId}>
      <span aria-hidden>{ICON[s]}</span> {STATUS_LABEL[s]}
    </span>
  );
}

const DECIMALS: Record<string, number> = { counts: 0, ms: 0, '%': 1, s: 2, 'V/min': 3, '/min': 2 };
const fmt = (v: number, unit: string) => `${v.toFixed(DECIMALS[unit] ?? 2)} ${unit}`;

function Spark({ m }: { m: HealthMetric }) {
  const W = 150, H = 30, P = 4;
  const vals = m.series.map((s) => s.value);
  if (!vals.length) return null;
  const lo = Math.min(...vals, m.baseline ? m.baseline.median - m.baseline.band : Infinity);
  const hi = Math.max(...vals, m.baseline ? m.baseline.median + m.baseline.band : -Infinity);
  const y = (v: number) => P + (1 - (v - lo) / (hi - lo || 1)) * (H - 2 * P);
  const x = (i: number) => P + (vals.length === 1 ? (W - 2 * P) / 2 : (i / (vals.length - 1)) * (W - 2 * P));
  const trig = new Set((m.triggers ?? []).map((t) => t.flight));
  return (
    <svg className="spark" viewBox={`0 0 ${W} ${H}`} role="img" aria-label={`${m.label} per flight, oldest to newest`}>
      {m.baseline && (
        <rect x={0} width={W} y={y(m.baseline.median + m.baseline.band)} height={Math.max(1, y(m.baseline.median - m.baseline.band) - y(m.baseline.median + m.baseline.band))} fill="#ffffff" opacity={0.06} />
      )}
      {m.series.map((s, i) => (
        <circle key={s.flight} cx={x(i)} cy={y(s.value)} r={trig.has(s.flight) ? 3.6 : 2.4} fill={trig.has(s.flight) ? '#f0b44c' : '#a9c4e8'}>
          <title>{`${s.flight} (${s.runId}): ${fmt(s.value, m.unit)}`}</title>
        </circle>
      ))}
    </svg>
  );
}

function MetricRow({ m, physical }: { m: HealthMetric; physical: string }) {
  const last = m.series.at(-1);
  return (
    <div className={`hmetric h-${m.status}`} data-testid={`hm-${physical}-${m.key}`}>
      <div className="hmetric-head">
        <Chip s={m.status} testId={`hs-${physical}-${m.key}`} />
        <span className="hmetric-label" title={m.what}>{m.label}</span>
        <span className="tabular muted nowrap">{last ? `latest ${fmt(last.value, m.unit)}` : 'no data'}</span>
        <Spark m={m} />
      </div>
      {m.status === 'insufficient' && <p className="muted small">Insufficient data: {m.reason}</p>}
      {m.baseline && (
        <p className="muted small">
          Baseline: median {fmt(m.baseline.median, m.unit)} ± {fmt(m.baseline.band, m.unit)} over {m.baseline.flights.length} flights of {physical}. {m.what}.
        </p>
      )}
      {m.status === 'watch' && (
        <ul className="htriggers" data-testid={`ht-${physical}-${m.key}`}>
          {m.triggers!.map((t) => (
            <li key={t.flight}>
              <strong>Watch · {m.label}</strong>: {fmt(t.value, m.unit)} in <code>{t.flight}</code> (as {t.runId}), {t.deviation > 0 ? '+' : ''}
              {fmt(t.deviation, m.unit)} from the median {fmt(t.baselineMedian, m.unit)} of its {t.baselineFlights.length} other flights (band ±{fmt(t.band, m.unit)}).{' '}
              <a href={replayHref(t.flight, t.runId, t.at)} className="evidence-link" data-testid="evidence-link" data-flight={t.flight} data-drone={t.runId} data-at={t.at ?? ''}>
                Open replay at the evidence ▸
              </a>
            </li>
          ))}
        </ul>
      )}
    </div>
  );
}

function DroneCard({ d }: { d: HealthDrone }) {
  const aircraft = d.metrics.filter((m) => m.group === 'aircraft');
  const lt = d.metrics.filter((m) => m.group !== 'aircraft');
  return (
    <article className="hdrone" data-testid={`health-${d.physical}`} aria-label={`Health of ${d.physical}`}>
      <header>
        <h3>
          {d.physical} <span className="muted small">marker {d.markerId ?? '—'} · {d.flights} comparable flight(s)</span>
        </h3>
      </header>
      <section aria-label="Aircraft health">
        <h4>
          Aircraft health <Chip s={d.groups.aircraft} testId={`hg-${d.physical}-aircraft`} />
        </h4>
        {aircraft.map((m) => (
          <MetricRow key={m.key} m={m} physical={d.physical} />
        ))}
      </section>
      <section aria-label="Link and tracking">
        <h4>
          Link and tracking <Chip s={d.groups.link === 'watch' || d.groups.tracking === 'watch' ? 'watch' : d.groups.link === 'insufficient' && d.groups.tracking === 'insufficient' ? 'insufficient' : 'typical'} testId={`hg-${d.physical}-link`} />
          <span className="muted small"> (radio and camera path, not the aircraft)</span>
        </h4>
        {lt.map((m) => (
          <MetricRow key={m.key} m={m} physical={d.physical} />
        ))}
      </section>
      <ul className="hlimits" data-testid={`hl-${d.physical}`}>
        {d.limitations.map((l) => (
          <li key={l.text}>
            Data limitation: {l.text}
            {l.flights.length > 0 && <span className="muted small"> ({l.flights.join(', ')})</span>}
          </li>
        ))}
      </ul>
    </article>
  );
}

export function FleetHealth() {
  const [data, setData] = useState<{ h: FleetHealthData | null; error: string | null } | null>(null);
  const [version, setVersion] = useState(0);
  useEffect(() => {
    let alive = true;
    void getJson<FleetHealthData>('/hw/api/health').then((r) => {
      if (alive) setData({ h: r.ok ? r.body : null, error: r.ok ? null : (r.error ?? `HTTP ${r.status}`) });
    });
    return () => {
      alive = false;
    };
  }, [version]);
  const h = data?.h;
  return (
    <section className="panel fleet-health" aria-labelledby="health-title" data-testid="fleet-health">
      <h2 id="health-title" className="panel-title">
        Fleet Health <span className="muted small">each drone against its own history · offline</span>
        <button type="button" className="ghost-btn" onClick={() => setVersion((v) => v + 1)}>
          Refresh
        </button>
      </h2>
      {!data && <p className="muted">Reading the flight logs…</p>}
      {data?.error && <p className="warn-text" data-testid="health-error">Fleet Health not available ({data.error}).</p>}
      {h && (
        <>
          <p className="muted small">
            A flight is outside its drone's band when it differs from the median of that drone's other flights by more than 3 × MAD (with a floor per metric).
            A drone is Watch when one of its newest {h.rules.recent} flights is outside; it needs {h.rules.baselineMin + 1} flights with a metric, else Insufficient data.
            Dry runs and non-live folders are left out.
          </p>
          <div className="hgrid">
            {h.drones.map((d) => (
              <DroneCard key={d.physical} d={d} />
            ))}
          </div>
          {h.unmapped.length > 0 && (
            <ul className="hlimits" data-testid="health-unmapped">
              {h.unmapped.map((u) => (
                <li key={u.flight + u.marker}>
                  Data limitation: {u.text} (<a href={replayHref(u.flight)}>{u.flight}</a>) — not attributed to any drone.
                </li>
              ))}
            </ul>
          )}
          {h.skipped.map((s) => (
            <p key={s} className="warn-text">{s}</p>
          ))}
        </>
      )}
    </section>
  );
}
