import { useMemo, useState } from 'react';
import { CalibrationPreview } from '../fleet/CalibrationPreview';
import { HW_STALE_S, hwDataState, type HwClient, type HwSnapshot } from '../hw/client';
import type { MissionSetupData, PhysicalDrone } from '../hw/protocol';
import { droneColor } from '../theme';

/**
 * Mission Setup (Step 3): what a hardware run would use, read from mission.yaml + hardware.yaml with the repo's own
 * loaders (through the read-only hardware adapter), plus the preflight / tracking / connection state the running
 * stack reports. Selection and take-off order are a BROWSER-ONLY PREVIEW: nothing is written or sent.
 *
 * Identities: physical drone (hardware.yaml key) + marker + calibration profile always travel together; the run id
 * (D1.. on the topics of a run) is only the take-off slot the preview assigns.
 */
interface Props {
  client: HwClient;
  snap: HwSnapshot;
}

const n = (v: number | null | undefined, d = 2, unit = '') => (v === null || v === undefined ? '—' : `${v.toFixed(d)}${unit}`);

const PROFILE_LABEL: Record<string, string> = {
  marker_yaw_offset_deg: 'yaw offset °',
  roll_trim: 'roll trim',
  pitch_trim: 'pitch trim',
  hover_throttle: 'hover thr',
  hover_ref_v_per_cell: 'hover ref V',
  hover_counts_per_volt: 'counts/V',
  hover_comp_max_counts: 'comp max',
  throttle_max: 'thr max',
  floor_assist_rc: 'floor assist',
  floor_assist_until_m: 'assist until m',
  liftoff_boost_counts: 'lift-off boost',
  low_pack_below_v: 'low pack < V',
  low_pack_counts: 'low pack +',
  low_pack_counts_per_volt: 'low pack /V',
  full_pack_above_v: 'full pack > V',
  full_pack_counts: 'full pack +',
};

function Setting({ label, value, source, testId }: { label: string; value: string; source?: string; testId?: string }) {
  return (
    <div className="setting">
      <dt>{label}</dt>
      <dd data-testid={testId}>
        {value}
        {source && <span className={`setting-src${source === 'launch override' ? ' is-override' : ''}`}>{source}</span>}
      </dd>
    </div>
  );
}

function initialOrder(s: MissionSetupData): { order: string[]; included: Set<string> } {
  const all = s.drones.map((d) => d.physical);
  const sess = s.selection.session.map((x) => x.physical).filter((p): p is string => !!p);
  if (s.selection.value && sess.length && !s.selection.error) {
    return { order: [...sess, ...all.filter((p) => !sess.includes(p))], included: new Set(sess) };
  }
  return { order: all, included: new Set(all) };
}

function TakeoffPreview({ s }: { s: MissionSetupData }) {
  const init = useMemo(() => initialOrder(s), [s]);
  const [order, setOrder] = useState(init.order);
  const [included, setIncluded] = useState(init.included);
  const byName = useMemo(() => Object.fromEntries(s.drones.map((d) => [d.physical, d])), [s]);
  const stagger = s.effective.staggerS ?? 0;
  const slots = order.filter((p) => included.has(p));
  const move = (p: string, dir: -1 | 1) => {
    const i = order.indexOf(p);
    const j = i + dir;
    if (j < 0 || j >= order.length) return;
    const next = [...order];
    [next[i], next[j]] = [next[j]!, next[i]!];
    setOrder(next);
  };
  const toggle = (p: string) => {
    const next = new Set(included);
    if (next.has(p)) next.delete(p);
    else next.add(p);
    setIncluded(next);
  };
  const changed = order.join() !== init.order.join() || [...included].sort().join() !== [...init.included].sort().join();
  const equiv = `drones:=${slots.map((p) => `m${byName[p]!.markerId}`).join(',')}`;

  return (
    <section className="panel setup-card setup-drones" aria-labelledby="drones-title">
      <h2 id="drones-title" className="panel-title">
        Drones and take-off order <span className="preview-tag">Preview only · not applied</span>
      </h2>
      <p className="form-hint">
        Physical drones from <code>{s.files.hardware}</code>. Reordering here changes nothing on disk or in a running mission.
        The executive arms run ids in order, each <strong>{n(stagger, 2, ' s')}</strong> (takeoff.stagger_s) after the previous.
      </p>
      <table className="setup-table" data-testid="drone-table">
        <thead>
          <tr>
            <th scope="col">Fly</th>
            <th scope="col">Order</th>
            <th scope="col">Run id (preview)</th>
            <th scope="col">Take-off offset</th>
            <th scope="col">Physical drone</th>
            <th scope="col">Marker</th>
            <th scope="col">Calibration profile (hardware.yaml)</th>
          </tr>
        </thead>
        <tbody>
          {order.map((p, i) => {
            const d: PhysicalDrone = byName[p]!;
            const slot = slots.indexOf(p);
            const runId = slot >= 0 ? `D${slot + 1}` : null;
            return (
              <tr key={p} data-physical={p} data-marker={d.markerId} className={slot < 0 ? 'is-off' : ''}>
                <td>
                  <input type="checkbox" checked={included.has(p)} onChange={() => toggle(p)} aria-label={`Fly physical drone ${p}`} data-testid={`fly-${p}`} />
                </td>
                <td className="order-btns">
                  <button type="button" onClick={() => move(p, -1)} disabled={i === 0} aria-label={`Move ${p} earlier`} data-testid={`up-${p}`}>
                    ▲
                  </button>
                  <button type="button" onClick={() => move(p, 1)} disabled={i === order.length - 1} aria-label={`Move ${p} later`} data-testid={`down-${p}`}>
                    ▼
                  </button>
                </td>
                <td data-testid={`run-${p}`}>
                  {runId ? (
                    <span className="run-pill" style={{ '--drone': droneColor(slot) } as React.CSSProperties}>
                      run {runId}
                    </span>
                  ) : (
                    <span className="muted">not flown</span>
                  )}
                </td>
                <td className="tabular" data-testid={`offset-${p}`}>{runId ? `+${(slot * stagger).toFixed(1)} s` : '—'}</td>
                <td>
                  <strong className="phys-name">{p}</strong>
                  <span className="muted small">{d.ip ?? 'no ip'}</span>
                </td>
                <td className="tabular" data-testid={`marker-${p}`}>m{d.markerId}</td>
                <td className="profile" data-testid={`profile-${p}`}>
                  {d.profileSet.length === 0 && <span className="muted">defaults</span>}
                  {d.profileSet.map((k) => (
                    <span key={k} className="profile-item">
                      {PROFILE_LABEL[k] ?? k} <b>{String(d.profile[k])}</b>
                    </span>
                  ))}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
      <p className="equiv">
        Same order as a launch argument (for reference, not applied): <code data-testid="equiv-selection">{slots.length ? equiv : 'no drone selected'}</code>
        {changed && <span className="preview-tag">differs from the active selection</span>}
        {s.selection.error && <span className="warn-text"> Active selection problem: {s.selection.error}</span>}
      </p>
    </section>
  );
}

function age(snap: HwSnapshot, key: string): { text: string; cls: string } {
  const a = snap.status?.ages[key];
  if (a === undefined) return { text: 'no message', cls: 'st-missing' };
  if (a > HW_STALE_S) return { text: `stale ${a.toFixed(0)} s`, cls: 'st-stale' };
  return { text: 'live', cls: 'st-live' };
}

function StateRow({ label, value, reason, fresh, ok, testId }: { label: string; value: string; reason?: string | null; fresh: { text: string; cls: string }; ok: boolean | null; testId?: string }) {
  return (
    <tr data-testid={testId}>
      <th scope="row">{label}</th>
      <td className={ok === null ? 'muted' : ok ? 'ok-text' : 'warn-text'}>{value}</td>
      <td className="reason">{reason ?? ''}</td>
      <td>
        <span className={`fresh ${fresh.cls}`}>{fresh.text}</span>
      </td>
    </tr>
  );
}

function LiveState({ snap, s }: { snap: HwSnapshot; s: MissionSetupData | null }) {
  const st = snap.status?.status ?? {};
  const ds = hwDataState(snap);
  const mission = st.mission;
  const plant = st.plant;
  const runIds = Array.from(new Set([...Object.keys(plant?.links ?? {}), ...Object.keys(snap.status?.markers ?? {})])).sort();
  const sess = Object.fromEntries((s?.selection.session ?? []).map((x) => [x.runId, x]));
  const rejected = mission?.outcome === 'PREFLIGHT_REJECTED';
  const label = (d: string) => {
    const mk = snap.status?.markers[d] ?? sess[d]?.markerId;
    const ph = s?.drones.find((x) => x.markerId === mk)?.physical;
    return `${d}${mk !== undefined ? ` · m${mk}` : ''}${ph ? ` · ${ph}` : ''}`;
  };
  return (
    <section className="panel setup-card setup-live" aria-labelledby="live-title">
      <h2 id="live-title" className="panel-title">
        Reported by the running stack
      </h2>
      {ds === 'no-adapter' && <p className="warn-text" data-testid="live-state-msg">Hardware adapter not connected. Start it with python3 dashboard/adapter/run_hw_adapter.py</p>}
      {ds === 'no-ros' && <p className="warn-text" data-testid="live-state-msg">No ROS connection: {snap.adapter?.rosReason}</p>}
      {ds === 'waiting' && snap.connection === 'open' && <p className="muted" data-testid="live-state-msg">No message from the hardware stack yet (is the dry run started on ROS_DOMAIN_ID {snap.adapter?.domainId}?).</p>}
      <table className="state-table" data-testid="state-table">
        <tbody>
          <StateRow
            label="Preflight"
            value={rejected ? 'REJECTED' : mission?.outcome ? `${mission.outcome}` : mission?.phase ? `phase ${mission.phase}` : '—'}
            reason={rejected ? mission?.stopReason : mission?.stopReason && mission.outcome ? mission.stopReason : null}
            fresh={age(snap, 'mission')}
            ok={rejected ? false : mission?.phase ? true : null}
            testId="state-preflight"
          />
          <StateRow
            label="Tracking (perception)"
            value={st.perception ? (st.perception.ready ? `ready · ${st.perception.source ?? ''}` : 'not ready') : '—'}
            reason={st.perception?.reason ?? st.perception?.error}
            fresh={age(snap, 'perception')}
            ok={st.perception ? !!st.perception.ready : null}
            testId="state-perception"
          />
          <StateRow
            label="Camera"
            value={st.camera ? `${st.camera.calibrated ? 'calibrated' : 'not calibrated'} · ${n(st.camera.hz, 1)} Hz` : '—'}
            fresh={age(snap, 'camera')}
            ok={st.camera ? !!st.camera.calibrated : null}
          />
          <StateRow
            label="Clock sync"
            value={st.timeSync ? (st.timeSync.synced ? 'synced' : 'not synced') : '—'}
            reason={st.timeSync?.reason}
            fresh={age(snap, 'timeSync')}
            ok={st.timeSync ? !!st.timeSync.synced : null}
          />
          <StateRow
            label="Links (all)"
            value={plant ? (plant.allLinksOk ? 'all OK' : 'not all OK') : '—'}
            fresh={age(snap, 'plant')}
            ok={plant ? !!plant.allLinksOk : null}
          />
        </tbody>
      </table>
      {runIds.length > 0 && age(snap, 'plant').cls !== 'st-live' && (
        <p className="warn-text" data-testid="state-drones-stale">
          Per-drone values below are the last plant status received ({age(snap, 'plant').text}); they may no longer be true.
        </p>
      )}
      {runIds.length > 0 && (
        <table className={`state-table per-drone${age(snap, 'plant').cls === 'st-live' ? '' : ' is-stale'}`} data-testid="state-drones">
          <thead>
            <tr>
              <th scope="col">Run id · marker · physical</th>
              <th scope="col">Link</th>
              <th scope="col">RTT</th>
              <th scope="col">Detections</th>
              <th scope="col">Heading</th>
              <th scope="col">Acc. calibration</th>
            </tr>
          </thead>
          <tbody>
            {runIds.map((d) => {
              const l = plant?.links[d];
              const acc = plant?.accCalibration[d];
              const hd = plant?.heading[d];
              const hz = snap.status?.detectionHz[d];
              return (
                <tr key={d} data-run={d}>
                  <th scope="row">{label(d)}</th>
                  <td className={l ? (l.link_ok ? 'ok-text' : 'warn-text') : 'muted'}>
                    {l ? `${l.state ?? ''} ${l.link_ok ? 'OK' : 'NOT OK'}` : '—'}
                    {l?.last_error && <span className="reason"> {l.last_error}</span>}
                  </td>
                  <td className="tabular">{n(l?.rtt_ms, 0, ' ms')}</td>
                  <td className={hz ? 'ok-text' : 'warn-text'}>{hz === undefined ? '—' : `${hz.toFixed(1)} /s`}</td>
                  <td className={hd ? (hd.ready ? 'ok-text' : 'warn-text') : 'muted'}>{hd ? `${hd.mode ?? ''} ${hd.ready ? 'ready' : 'not ready'}` : '—'}</td>
                  <td className={acc ? (acc.ready ? 'ok-text' : 'warn-text') : 'muted'}>
                    {acc ? acc.state : '—'}
                    {acc?.reason && <span className="reason"> {acc.reason}</span>}
                  </td>
                </tr>
              );
            })}
          </tbody>
        </table>
      )}
      <p className="form-hint">
        The executive's WAIT_SENSORS checklist itself is only logged, not published, so each input is shown as its own topic reports it.
      </p>
    </section>
  );
}

export function MissionSetup({ client, snap }: Props) {
  const setup = snap.setup;
  if (!setup) {
    return (
      <main className="setup">
        <section className="panel setup-card">
          <h2 className="panel-title">Mission Setup</h2>
          <p className="warn-text" data-testid="setup-error">{snap.setupError ?? 'Loading the mission configuration…'}</p>
        </section>
      </main>
    );
  }
  if (!setup.ok) {
    return (
      <main className="setup">
        <section className="panel setup-card">
          <h2 className="panel-title">Mission Setup</h2>
          <p className="warn-text" data-testid="setup-error">{setup.error}</p>
        </section>
      </main>
    );
  }
  const e = setup.effective;
  const given = setup.launchArgs.given;
  const src = (k: string) => (k in given ? 'launch override' : 'launch default');
  const reportedTask = snap.status?.status.mission?.task;
  const reportedDry = snap.status?.dryRun;
  return (
    <main className="setup">
      <section className="panel setup-card setup-effective" aria-labelledby="eff-title">
        <h2 id="eff-title" className="panel-title">
          Effective mission <span className="muted small">read-only · {setup.files.mission} + {setup.files.hardware}</span>
          <button type="button" className="ghost-btn" onClick={() => void client.loadSetup()}>
            Re-read files
          </button>
        </h2>
        <dl className="settings-grid">
          <Setting label="Task" value={e.task} source={src('task')} testId="eff-task" />
          <Setting label="Wave duration" value={n(e.waveSeconds, 1, ' s')} source={src('wave_seconds')} testId="eff-wave" />
          <Setting label="Wave period" value={`${n(e.wavePeriodS, 1, ' s')} · amplitude ${n(e.waveAmplitudeM, 2, ' m')}`} source="mission.yaml wave" testId="eff-period" />
          <Setting label="Hover height" value={n(e.hoverHeightM, 2, ' m')} source="mission.yaml flight" testId="eff-hover" />
          <Setting label="Camera mode" value={e.camera.label} source={'vision' in given || 'd455_port' in given ? 'launch override' : 'launch default'} testId="eff-camera" />
          <Setting label="Take-off stagger" value={n(e.staggerS, 2, ' s')} source="mission.yaml takeoff" testId="eff-stagger" />
          <Setting
            label="Arena"
            value={`${n(e.arena.sizeX, 1)} × ${n(e.arena.sizeY, 1)} m · ceiling ${n(e.arena.maxHeight, 2, ' m')}${e.arena.geofence ? ` · geofence ±${n(e.arena.geofence.halfX, 2)} × ±${n(e.arena.geofence.halfY, 2)} m` : ''}`}
            source="mission.yaml arena"
            testId="eff-arena"
          />
          <Setting label="Dry run" value={e.dryRun ? 'yes (never armed)' : 'NO: drones are armed'} source={src('dry_run')} testId="eff-dry" />
          <Setting label="Camera mount" value={`${n(e.cameraMount.heightM, 2, ' m')} · yaw ${n(e.cameraMount.yawDeg, 1, '°')} · ${e.cameraMount.calibrationFile ?? 'no calibration file'}`} source="hardware.yaml camera" />
          <Setting label="Preflight limits" value={Object.entries(e.preflight).map(([k, v]) => `${k} ${v}`).join(' · ')} source="mission.yaml preflight" />
        </dl>
        <div className="overrides" data-testid="overrides">
          <h3>Launch overrides</h3>
          {setup.launchArgs.source ? (
            <p>
              Given to the adapter (<code>--launch-args</code>): <code>{setup.launchArgs.source}</code>
            </p>
          ) : (
            <p className="muted">None given. Start the adapter with <code>--launch-args "…"</code> (the same arguments as your launch) to show them here.</p>
          )}
          <p>
            Reported by the running stack:{' '}
            <span data-testid="reported-task">task {reportedTask ?? '—'}</span> ·{' '}
            <span data-testid="reported-dry">dry_run {reportedDry === null || reportedDry === undefined ? '—' : String(reportedDry)}</span>
            {reportedTask && reportedTask !== e.task && <span className="warn-text"> · differs from the file/launch arguments above</span>}
          </p>
          {setup.warnings.map((w) => (
            <p key={w} className="warn-text">{w}</p>
          ))}
          {setup.incomplete.length > 0 && <p className="warn-text">hardware.yaml incomplete for a launch: {setup.incomplete.join('; ')}</p>}
        </div>
      </section>
      <TakeoffPreview key={JSON.stringify(setup.selection) + setup.drones.map((d) => d.physical).join()} s={setup} />
      <CalibrationPreview drones={setup.drones} />
      <LiveState snap={snap} s={setup} />
    </main>
  );
}
