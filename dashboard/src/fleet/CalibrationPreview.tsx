import { useEffect, useMemo, useState } from 'react';
import { getJson } from '../hw/client';
import type { PhysicalDrone } from '../hw/protocol';
import { replayHref, type Calibration, type CalSample } from './types';

/**
 * Throttle-voltage calibration preview of ONE PHYSICAL drone (hardware.yaml key), offline. The fit is
 * tools/fit_hover_throttle.py's own (samples, selection, robust fit), run by the read-only adapter. The page only
 * shows it and lets you download a hardware.yaml diff for manual review: nothing is applied from here.
 * The drone is chosen by its physical name, so the take-off order preview above cannot change whose profile this is.
 */
const C = { need: '#22c3e6', sent: '#93a4bb', eff: '#e05cf0', current: '#e6edf6', candidate: '#22c3e6', grid: '#1a2a40', axis: '#2a3d58' };
const f0 = (v: number | null | undefined) => (v === null || v === undefined ? '—' : v.toFixed(0));
const f2 = (v: number | null | undefined) => (v === null || v === undefined ? '—' : v.toFixed(2));

function Chart({ cal }: { cal: Calibration }) {
  const fit = cal.fit!;
  const W = 640, H = 300, L = 54, R = 14, T = 14, B = 36;
  const vs = cal.samples.map((s) => s.v);
  const v0 = Math.min(3.6, ...vs) - 0.02, v1 = Math.max(4.25, ...vs) + 0.02;
  const ys = [...cal.samples.flatMap((s) => [s.need, s.sent, s.eff ?? s.need]), ...fit.curveCandidate.filter(([v]) => v >= v0 && v <= v1).map(([, y]) => y)];
  const y0 = Math.floor((Math.min(...ys) - 10) / 20) * 20, y1 = Math.ceil((Math.max(...ys) + 10) / 20) * 20;
  const x = (v: number) => L + ((v - v0) / (v1 - v0)) * (W - L - R);
  const y = (c: number) => T + (1 - (c - y0) / (y1 - y0)) * (H - T - B);
  const path = (pts: [number, number | null][]) =>
    pts.filter(([v, c]) => c !== null && v >= v0 && v <= v1).map(([v, c], i) => `${i ? 'L' : 'M'}${x(v).toFixed(1)},${y(c!).toFixed(1)}`).join('');
  const xt: number[] = [];
  for (let v = Math.ceil(v0 * 10) / 10; v <= v1; v += 0.1) xt.push(Math.round(v * 10) / 10);
  const yt: number[] = [];
  for (let c = y0; c <= y1; c += 40) yt.push(c);
  const tip = (s: CalSample) =>
    `${s.flight} ${s.runId} · ${s.v.toFixed(3)} V\nneed ${s.need.toFixed(0)} · sent ${s.sent.toFixed(0)}${s.eff !== null ? ` · recorded line ${s.eff.toFixed(0)}` : ''}${s.kept ? '' : ' · outlier (not fitted)'}`;
  const lastCand = fit.curveCandidate.filter(([v]) => v <= v1).at(-1)!;
  const lastCur = fit.curveCurrent.filter(([v, c]) => v <= v1 && c !== null).at(-1);
  return (
    <figure className="cal-chart" data-testid="cal-chart">
      <svg viewBox={`0 0 ${W} ${H}`} role="img" aria-label={`Hover throttle against battery voltage for ${cal.physical}: samples, current and candidate lines`}>
        <rect x={x(fit.vMin)} y={T} width={Math.max(1, x(fit.vMax) - x(fit.vMin))} height={H - T - B} fill="#ffffff" opacity={0.04} />
        {yt.map((c) => (
          <g key={c}>
            <line x1={L} x2={W - R} y1={y(c)} y2={y(c)} stroke={C.grid} />
            <text x={L - 6} y={y(c) + 4} textAnchor="end" className="cal-tick">{c}</text>
          </g>
        ))}
        {xt.map((v) => (
          <text key={v} x={x(v)} y={H - B + 16} textAnchor="middle" className="cal-tick">{v.toFixed(1)}</text>
        ))}
        <line x1={L} x2={W - R} y1={H - B} y2={H - B} stroke={C.axis} />
        <text x={(L + W - R) / 2} y={H - 4} textAnchor="middle" className="cal-axis">battery per cell [V] (shaded: voltage range of the samples)</text>
        <text x={12} y={T + (H - T - B) / 2} textAnchor="middle" className="cal-axis" transform={`rotate(-90 12 ${T + (H - T - B) / 2})`}>throttle [counts]</text>
        {cal.samples.map((s, i) => (
          <circle key={`s${i}`} cx={x(s.v)} cy={y(s.sent)} r={1.6} fill={C.sent} opacity={0.5}>
            <title>{tip(s)}</title>
          </circle>
        ))}
        {cal.samples.filter((s) => s.eff !== null).map((s, i) => (
          <rect key={`e${i}`} x={x(s.v) - 2} y={y(s.eff!) - 2} width={4} height={4} fill={C.eff} opacity={0.8} transform={`rotate(45 ${x(s.v)} ${y(s.eff!)})`}>
            <title>{tip(s)}</title>
          </rect>
        ))}
        {cal.samples.map((s, i) => (
          <circle key={`n${i}`} cx={x(s.v)} cy={y(s.need)} r={4} fill={s.kept ? C.need : 'none'} stroke={s.kept ? '#0b1626' : C.need} strokeWidth={s.kept ? 1 : 1.5} opacity={s.kept ? 0.85 : 1}>
            <title>{tip(s)}</title>
          </circle>
        ))}
        <path d={path(fit.curveCurrent)} fill="none" stroke={C.current} strokeWidth={2} strokeDasharray="6 4" />
        <path d={path(fit.curveCandidate)} fill="none" stroke={C.candidate} strokeWidth={2} />
        {lastCur && <text x={x(lastCur[0]) - 4} y={y(lastCur[1]!) - 8} textAnchor="end" className="cal-label">current</text>}
        <text x={x(lastCand[0]) - 4} y={y(lastCand[1]) + 16} textAnchor="end" className="cal-label">candidate</text>
      </svg>
      <figcaption className="cal-legend">
        <span><i className="lg-dot" style={{ background: C.need }} /> hover need (sent − 75 × vertical accel), 1 s windows; hollow = outlier, not fitted</span>
        <span><i className="lg-dot small" style={{ background: C.sent }} /> throttle sent</span>
        <span><i className="lg-diamond" style={{ background: C.eff }} /> hover line the bridge applied (hover_throttle_eff, recorded)</span>
        <span><i className="lg-line dashed" /> current profile</span>
        <span><i className="lg-line" style={{ borderColor: C.candidate }} /> candidate</span>
      </figcaption>
    </figure>
  );
}

function download(name: string, text: string, type = 'text/x-diff') {
  const url = URL.createObjectURL(new Blob([text], { type }));
  const a = document.createElement('a');
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

function Diff({ text }: { text: string }) {
  return (
    <pre className="yaml-diff" data-testid="cal-diff">
      {text.split('\n').map((l, i) => (
        <span key={i} className={l.startsWith('+') && !l.startsWith('+++') ? 'add' : l.startsWith('-') && !l.startsWith('---') ? 'del' : l.startsWith('@@') ? 'hunk' : ''}>
          {l}
          {'\n'}
        </span>
      ))}
    </pre>
  );
}

export function CalibrationPreview({ drones }: { drones: PhysicalDrone[] }) {
  const names = drones.map((d) => d.physical);
  const [physical, setPhysical] = useState(names.includes('D3') ? 'D3' : (names[0] ?? ''));
  const [chosen, setChosen] = useState<Record<string, string[] | null>>({});      // per drone; null = fitter default
  const picked = chosen[physical] ?? null;
  const url = `/hw/api/calibration?drone=${encodeURIComponent(physical)}${picked ? `&flights=${encodeURIComponent(picked.join(','))}` : ''}`;
  const [loaded, setLoaded] = useState<{ url: string; cal: Calibration | null; error: string | null } | null>(null);
  useEffect(() => {
    if (!physical) return;
    let alive = true;
    void getJson<Calibration>(url).then((r) => {
      if (!alive) return;
      setLoaded({ url, cal: r.ok ? r.body : null, error: r.ok ? null : ((r.body as unknown as { errors?: string[] })?.errors?.join('; ') ?? r.error ?? `HTTP ${r.status}`) });
    });
    return () => {
      alive = false;
    };
  }, [url, physical]);
  const cur = loaded?.url === url ? loaded : null;
  // while a refit loads, keep the previous result of the same drone on screen (marked as refitting)
  const stale = !cur && loaded?.cal?.physical === physical ? loaded.cal : null;
  const cal = cur?.cal ?? stale;
  const used = useMemo(() => new Set(picked ?? cal?.usedFlights ?? []), [cal, picked]);
  const toggle = (id: string) => {
    const base = picked ?? cal?.usedFlights ?? [];
    const next = base.includes(id) ? base.filter((x) => x !== id) : [...base, id];
    setChosen({ ...chosen, [physical]: next });
  };
  const p = cal?.profile;
  const fit = cal?.fit ?? null;
  const ins = cal?.status === 'insufficient';
  return (
    <section className="panel setup-card cal-preview" aria-labelledby="cal-title" data-testid="cal-preview">
      <h2 id="cal-title" className="panel-title">
        Throttle–voltage calibration preview <span className="preview-tag">Offline · nothing is applied</span>
      </h2>
      <div className="cal-controls">
        <label>
          Physical drone{' '}
          <select value={physical} onChange={(e) => setPhysical(e.target.value)} data-testid="cal-drone">
            {drones.map((d) => (
              <option key={d.physical} value={d.physical}>
                {d.physical} · marker {d.markerId}
              </option>
            ))}
          </select>
        </label>
        <span className="muted small">
          Fit by <code>tools/fit_hover_throttle.py</code> (its windows, flight choice and robust fit) on the flight logs of this drone's marker.
          The take-off order preview above does not change whose profile this is.
        </span>
      </div>
      {!cur && <p className="muted" data-testid="cal-loading">{stale ? 'Refitting' : 'Fitting'} {physical}…</p>}
      {cur?.error && <p className="warn-text" data-testid="cal-error">Calibration not available: {cur.error}</p>}
      {cal && (
        <>
          <p className="cal-identity" data-testid="cal-identity">
            Profile <strong>{cal.physical}</strong> · marker <strong>{cal.markerId ?? '—'}</strong> · samples are taken by the marker recorded in each flight, never by run id
          </p>
          <div className={`cal-status ${ins ? 'st-insufficient' : 'st-candidate'}`} data-testid="cal-status" aria-busy={!cur}>
            <span className="chip">{ins ? '◌ Insufficient data' : '● Candidate ready for review'}</span>
            {cal.statusReason && <span>{cal.statusReason}</span>}
            <span className="muted small">{cal.selection}</span>
          </div>
          {fit && (
            <div className="cal-grid">
              <table className="cal-table" data-testid="cal-table">
                <thead>
                  <tr>
                    <th scope="col" />
                    <th scope="col">Current profile</th>
                    <th scope="col">Candidate</th>
                  </tr>
                </thead>
                <tbody>
                  <tr>
                    <th scope="row">Hover throttle at the reference</th>
                    <td data-testid="cal-cur-b">{f0(p?.hoverThrottle)}</td>
                    <td data-testid="cal-new-b">{fit.hoverAtRef}</td>
                  </tr>
                  <tr>
                    <th scope="row">Counts per volt</th>
                    <td>{f0(p?.countsPerVolt)}</td>
                    <td data-testid="cal-new-k">
                      {fit.countsPerVolt}
                      {fit.slopeFixed && <span className="muted small"> (kept/clipped)</span>}
                    </td>
                  </tr>
                  <tr>
                    <th scope="row">Reference voltage</th>
                    <td>{p?.refV === null ? 'not set (no compensation)' : `${f2(p?.refV)} V`}</td>
                    <td data-testid="cal-ref">
                      {fit.refV.toFixed(2)} V{fit.refV !== cal.refFitter && <span className="muted small"> (converted from the fitter's {cal.refFitter} V: {fit.hoverAt413} there)</span>}
                    </td>
                  </tr>
                  <tr>
                    <th scope="row">Compensation cap</th>
                    <td colSpan={2}>
                      ±{f0(fit.capCounts)} counts{fit.capFromV !== null && <span className="muted small"> · candidate at the cap below {fit.capFromV.toFixed(2)} V</span>}
                    </td>
                  </tr>
                  {Object.entries(fit.at).map(([v, a]) => (
                    <tr key={v}>
                      <th scope="row">Hover line at {Number(v).toFixed(2)} V</th>
                      <td>{f0(a.current)}</td>
                      <td>{a.candidate}</td>
                    </tr>
                  ))}
                  <tr>
                    <th scope="row">RMS error on these samples</th>
                    <td>{f0(fit.rmsCurrent)} counts{fit.meanErrCurrent !== null && <span className="muted small"> (mean {fit.meanErrCurrent > 0 ? '+' : ''}{fit.meanErrCurrent.toFixed(0)})</span>}</td>
                    <td data-testid="cal-sd">{fit.rmsCandidate.toFixed(0)} counts · residual sd {fit.residualSd.toFixed(0)}</td>
                  </tr>
                  <tr>
                    <th scope="row">Data</th>
                    <td colSpan={2} data-testid="cal-data">
                      {fit.flights} flight(s) · {fit.samplesUsed} of {fit.samplesTotal} s used · {fit.vMin.toFixed(2)}–{fit.vMax.toFixed(2)} V
                    </td>
                  </tr>
                  <tr>
                    <th scope="row">Recorded line − today's profile</th>
                    <td colSpan={2}>
                      {fit.effMinusProfile === null ? 'not recorded in these flights' : `${fit.effMinusProfile > 0 ? '+' : ''}${fit.effMinusProfile.toFixed(0)} counts (bridge hover_throttle_eff, smoothed V + low-pack)`}
                    </td>
                  </tr>
                </tbody>
              </table>
              <Chart cal={cal} />
            </div>
          )}
          {(cal.warnings.length > 0 || cal.limitations.length > 0) && (
            <ul className="cal-notes" data-testid="cal-warnings">
              {cal.warnings.map((w) => (
                <li key={w} className="warn-text">⚠ {w}</li>
              ))}
              {cal.limitations.map((w) => (
                <li key={w} className="muted">Data limitation: {w}</li>
              ))}
            </ul>
          )}
          <details className="cal-flights" open>
            <summary>
              Flights ({cal.usedFlights.length} used) · {picked ? 'your choice' : 'the fitter\'s default'}
              {picked && (
                <button type="button" className="link-btn" onClick={() => setChosen({ ...chosen, [physical]: null })} data-testid="cal-reset">
                  back to the fitter's default
                </button>
              )}
            </summary>
            <table className="cal-flight-table" data-testid="cal-flights">
              <thead>
                <tr>
                  <th scope="col">Use</th>
                  <th scope="col">Flight</th>
                  <th scope="col">Run id(s)</th>
                  <th scope="col">Hover s</th>
                  <th scope="col">Voltage</th>
                  <th scope="col">Identity</th>
                  <th scope="col">Note</th>
                </tr>
              </thead>
              <tbody>
                {cal.candidates.map((c) => (
                  <tr key={c.id} className={c.excluded ? 'is-excluded' : ''} data-flight={c.id}>
                    <td>
                      <input type="checkbox" checked={used.has(c.id)} disabled={!!c.excluded} onChange={() => toggle(c.id)} aria-label={`use ${c.id}`} data-testid={`cal-use-${c.id}`} />
                    </td>
                    <td>
                      <a href={replayHref(c.id, c.runIds[0])}>{c.id}</a>
                    </td>
                    <td>{c.runIds.join(', ') || '—'}</td>
                    <td className="tabular">{c.windows}</td>
                    <td className="tabular">{c.vMin === null ? '—' : `${c.vMin.toFixed(2)}–${c.vMax!.toFixed(2)}`}</td>
                    <td className={c.identityCertain ? '' : 'muted'}>{c.identity}</td>
                    <td className="small">
                      {c.excluded ?? (c.default ? 'fitter default' : '')}
                      {!c.excluded && !c.effRecorded && <span className="muted"> · no recorded line</span>}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </details>
          <div className="cal-export" data-testid="cal-export">
            <h3>Proposed hardware.yaml change (for manual review)</h3>
            {cal.export?.available ? (
              <>
                <Diff text={cal.export.diff!} />
                <div className="cal-export-actions">
                  <button type="button" className="ghost-btn" onClick={() => download(cal.export!.filename!, cal.export!.diff!)} data-testid="cal-download">
                    Download {cal.export.filename}
                  </button>
                  <button
                    type="button"
                    className="ghost-btn"
                    onClick={() => download(`calibration_${cal.physical}.json`, JSON.stringify({ ...cal, samples: cal.samples }, null, 1), 'application/json')}
                    data-testid="cal-download-json"
                  >
                    Download fit and samples (JSON)
                  </button>
                </div>
                <p className="form-hint">
                  The dashboard never writes hardware.yaml. To apply: review the diff, then <code>git apply</code> it (or edit by hand) on the flight PC;
                  rebuild where install/ is a copy.
                </p>
              </>
            ) : (
              <p className="muted" data-testid="cal-no-export">No export: {cal.export?.reason ?? cal.statusReason ?? 'no candidate'}</p>
            )}
          </div>
        </>
      )}
    </section>
  );
}
