"""TEST DATA (fixture) for the hardware views: hardware-SHAPED messages, no ROS, no drones, no camera.

Used by `run_hw_adapter.py --fixture` (labelled "Test data (fixture)" in the browser) and by the tests, which also
write fixture RECORDINGS in the hw_recorder_node format (record.jsonl, report, manifest) for Previous Flights.
It proves the dashboard plumbing only, nothing about the flight stack.

The flight: run ids D1..Dn = the drones with `markers` in this order (like drones:=m3,m2,m1), staggered take-off,
line (or circle) wave, landing. Every per-drone value differs by run id, so a value drawn on the wrong drone shows.
"""
from __future__ import annotations

import json
import math
import os
import random
import threading
import time
from types import SimpleNamespace as NS

PRE_S, PREFLIGHT_S, CLIMB_S, SETTLE_S, ACQ_S, LAND_S = 2.0, 2.0, 6.0, 3.0, 4.0, 6.0


def _stamp(t):
    sec = math.floor(t)
    return NS(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


def odom_msg(t, p, sigma=0.02):
    cov = [0.0] * 36
    for i in range(3):
        cov[7 * i] = sigma * sigma
    return NS(header=NS(stamp=_stamp(t), frame_id='map'), child_frame_id='map',
              pose=NS(pose=NS(position=NS(x=p[0], y=p[1], z=p[2])), covariance=cov),
              twist=NS(twist=NS(linear=NS(x=0.0, y=0.0, z=0.0)), covariance=[0.0] * 36))


def traj_msg(t, refs: dict):
    ids = list(refs)
    z = NS(linear=NS(x=0.0, y=0.0, z=0.0))
    return NS(header=NS(stamp=_stamp(t), frame_id='map'), joint_names=ids,
              points=[NS(transforms=[NS(translation=NS(x=refs[d][0], y=refs[d][1], z=refs[d][2])) for d in ids],
                         velocities=[z] * len(ids), accelerations=[z] * len(ids), time_from_start=_stamp(0.0))])


class FixtureFlight:
    """Deterministic fixture flight. Times are seconds since the start; `epoch` turns them into system time."""

    def __init__(self, markers=(3, 2, 1), task='line', wave_s=18.0, stagger_s=2.0, dry_run=False, reject=None,
                 epoch=1_764_900_000.0, seed=7):
        self.markers = list(markers)
        self.ids = [f'D{i + 1}' for i in range(len(self.markers))]
        self.n = len(self.ids)
        self.task, self.wave_s, self.stagger, self.dry_run, self.reject = task, wave_s, stagger_s, dry_run, reject
        self.epoch = epoch
        self.rng = random.Random(seed)
        self.t_arm = PRE_S + PREFLIGHT_S
        self.t_alt = self.t_arm + self.stagger * (self.n - 1) + CLIMB_S
        self.t_acq = self.t_alt + SETTLE_S
        self.t_wave = self.t_acq + ACQ_S
        self.t_land = self.t_wave + wave_s
        self.t_done = self.t_land + LAND_S if not reject else PRE_S + PREFLIGHT_S + 0.5
        self.duration = self.t_done + 2.0
        self.events = []

    # ------------------------------------------------------------------ geometry
    def home(self, i):
        return (0.05, (i - (self.n - 1) / 2) * 0.75, 0.03)

    def slot(self, i, t):
        if self.task == 'circle':
            a = 2 * math.pi * i / self.n + 2 * math.pi * max(0.0, t - self.t_wave) / 28.0
            return (0.85 * math.cos(a), 0.85 * math.sin(a))
        return self.home(i)[:2]

    def phase(self, t):
        if self.reject:
            return 'WAIT_SENSORS' if t < PRE_S else 'PREFLIGHT' if t < self.t_done else 'DONE'
        for name, t1 in (('WAIT_SENSORS', PRE_S), ('PREFLIGHT', self.t_arm), ('TAKEOFF', self.t_alt),
                         ('SETTLE', self.t_acq), ('ACQUIRE', self.t_wave), ('WAVE', self.t_land),
                         ('LAND', self.t_done)):
            if t < t1:
                return name
        return 'DONE'

    def cmd(self, i, t):
        """Commanded target of run id i at t (None before take-off)."""
        if self.reject or t < self.t_arm + i * self.stagger:
            return None
        hx, hy, _ = self.home(i)
        climb = min(1.0, max(0.0, (t - self.t_arm - i * self.stagger) / CLIMB_S))
        z = 0.03 + 0.97 * (climb * climb * (3 - 2 * climb))
        x, y = hx, hy
        if t >= self.t_acq:
            sx, sy = self.slot(i, t)
            f = min(1.0, (t - self.t_acq) / ACQ_S)
            x, y = hx + (sx - hx) * f, hy + (sy - hy) * f
        if self.t_wave <= t < self.t_land:
            ramp = min(1.0, (t - self.t_wave) / 3.0, (self.t_land - t) / 3.0)
            z = 1.0 + 0.2 * ramp * math.sin(2 * math.pi * (t - self.t_wave) / 6.0 - 2 * math.pi * i / self.n)
        if t >= self.t_land:
            z = max(0.03, 1.0 - (t - self.t_land) / (LAND_S - 1.0))
        return (x, y, z)

    def est(self, i, t):
        """Estimate: the command 0.3 s late plus a per-drone offset (so drones are told apart) and noise."""
        c = self.cmd(i, max(0.0, t - 0.3))
        hx, hy, hz = self.home(i)
        if c is None or self.dry_run:          # dry run: nothing is armed, the drones stay on the floor
            c = (hx, hy, hz)
        off = 0.01 * (i + 1)
        return (c[0] + off + self.rng.gauss(0, 0.005), c[1] - off + self.rng.gauss(0, 0.005),
                max(0.0, c[2] + self.rng.gauss(0, 0.004)))

    def armed(self, i, t):
        return (not self.reject) and self.t_arm + i * self.stagger <= t < self.t_done

    # ------------------------------------------------------------------ messages
    def tick(self, t):
        """(topic, kind, payload) of one instant. kind: 'odom' / 'traj' payload dicts, 'json' dict."""
        T = self.epoch + t
        out = []
        cmds = {}
        for i, d in enumerate(self.ids):
            e = self.est(i, t)
            out.append((f'/swarm/{d}/estimated_state', 'odom', {'stamp': T, 'p': [round(v, 4) for v in e],
                                                                 'v': [0.0, 0.0, 0.0], 'var': [4e-4] * 3}))
            lost = (i == 1 and self.t_wave + 5 <= t < self.t_wave + 6.5)        # D2 loses tracking for 1.5 s
            out.append((f'/swarm/{d}/estimator_health', 'json', {
                'stamp': T, 'predicted_to_s': T, 'status': 'COAST' if lost else 'TRACKING',
                'age_s': {'xy': (0.4 if lost else 0.03 + 0.01 * i), 'cam1': 0.03}, 'max_pos_sigma_m': 0.02}))
            c = self.cmd(i, t)
            if c is not None:
                cmds[d] = c
            armed = self.armed(i, t)
            v = 4.15 - 0.05 * i - (0.004 * max(0.0, t - self.t_arm) if armed else 0.0)
            thr = 1000 if not armed else int(1600 + 10 * i + 40 * math.sin(t))
            rtt = 0.018 + 0.006 * i + (0.08 if (i == 2 and self.t_wave + 8 <= t < self.t_wave + 9) else 0.0)
            link_ok = not (i == 2 and self.t_wave + 8.2 <= t < self.t_wave + 8.7)
            out.append((f'/swarm/{d}/telemetry', 'json', {
                'drone_id': d, 'stamp': T, 'armed': armed, 'fw_armed': armed and not self.dry_run,
                'link_ok': link_ok, 'connected': True, 'link_rtt_s': round(rtt, 4), 'battery_v_per_cell': round(v, 3),
                'battery_v_per_cell_smoothed': round(v + 0.01, 3), 'battery_percent': None,
                'rc_sent': None if self.dry_run else [1500, 1500, thr, 1500],
                'state': 'ARMED' if armed else 'IDLE', 'latch': None, 'dry_run': self.dry_run}))
        if cmds:
            out.append(('/swarm/desired_trajectory', 'traj', {'stamp': T, 'refs': {
                d: {'p': [round(v, 4) for v in p], 'v': [0, 0, 0], 'a': [0, 0, 0]} for d, p in cmds.items()}}))
        out.append(('/swarm/perception/detections', 'json', {
            'seq': int(t * 30), 't_capture': T, 'source': 'D455F_TRACKER',
            'detections': [{'drone_id': d, 'marker_id': self.markers[i]} for i, d in enumerate(self.ids)
                           if not (i == 1 and self.t_wave + 5 <= t < self.t_wave + 6.5)]}))
        return out

    def slow(self, t):
        """Low-rate status messages (1-2 Hz in the stack)."""
        T = self.epoch + t
        phase = self.phase(t)
        outcome = stop = None
        if phase == 'DONE':
            outcome, stop = (('PREFLIGHT_REJECTED', self.reject) if self.reject else ('COMPLETED', 'MISSION_COMPLETE'))
        ev = self._events(t)
        return [
            ('/swarm/mission_status', 'json', {
                'stamp': T, 'phase': phase, 'mission_t0': self.epoch + PRE_S if t >= PRE_S else None,
                't_rel': round(t - PRE_S, 2), 'task': self.task, 'tasks': [self.task], 'outcome': outcome,
                'stop_reason': stop, 'swarm_mode': 'CONTINUE', 'events': ev[-12:]}),
            ('/swarm/plant_status', 'json', {
                'model': 'PLUTO_HARDWARE_BRIDGE (MSP over TCP)', 'dry_run': self.dry_run,
                'all_links_ok': True, 'rc_packets_sent': int(t * 50 * self.n), 'rc_packets_lost': 0,
                'rc_would_send': {d: [1500, 1500, 1580 + 10 * i, 1500] for i, d in enumerate(self.ids)}
                if self.dry_run else None,
                'heading': {d: {'mode': 'fused', 'ready': True, 'fixes': 40} for d in self.ids},
                'acc_calibration': {d: {'state': 'OK', 'ready': True, 'reason': None} for d in self.ids},
                'links': {d: {'state': 'ARMED' if self.armed(i, t) else 'IDLE', 'connected': True, 'link_ok': True,
                              'rtt_ms': 18 + 6 * i, 'voltage_v': 4.1, 'rc_age_s': 0.02, 'reconnects': 0,
                              'last_error': None, 'fw_armed': self.armed(i, t) and not self.dry_run}
                          for i, d in enumerate(self.ids)}}),
            ('/swarm/supervisor_status', 'json', {'stamp': T, 'swarm_mode': 'CONTINUE',
                                                  'drone_mode': {d: 'CONTINUE' for d in self.ids}, 'faults': []}),
            ('/swarm/perception/status', 'json', {'ready': True, 'reason': None, 'error': None, 'frames': int(t * 60),
                                                  'detections': int(t * 60 * self.n), 'source': 'D455F_TRACKER',
                                                  'calibration': 'LOCKED', 'capture_to_detection_ms_mean': 38.0,
                                                  'capture_to_detection_ms_p95': 52.0}),
            ('/camera/rgbd/status', 'json', {'calibrated': True, 'camera_hz': 60.0, 'frames': int(t * 60),
                                             'dropped': 0, 'source': 'd455f_tracker'}),
            ('/swarm/time_sync/status', 'json', {'stamp': T, 'synced': True, 'reason': None,
                                                 'drones': {d: {'offset_ms': 0.0, 'link_delay_ms': 9 + 3 * i}
                                                            for i, d in enumerate(self.ids)}}),
        ]

    def _events(self, t):
        rel = lambda x: round(x - PRE_S, 2)
        out = []
        add = lambda at, k, det='': out.append([rel(at), k, det]) if t >= at else None
        add(PRE_S, 'MISSION_START', 'camera, perception, GCS, supervisor and controller live')
        if self.reject:
            add(self.t_done - 0.1, 'MISSION_END', f'PREFLIGHT_REJECTED {self.reject}')
            return out
        add(self.t_arm, 'ARM_AFTER_PREFLIGHT', 'min_ground_sep=0.750')
        if self.n >= 2:
            add(self.t_arm + self.stagger + 2.5, 'SLOW_LIFTOFF',
                f"['{self.ids[1]}'] rose late with no early riser: slow lift-off, not a marker swap")
        add(self.t_alt, 'ALTITUDE_REACHED')
        add(self.t_wave, 'WAVE_STARTED', f'{self.task} wave {self.wave_s:g} s')
        add(self.t_land, 'LANDING_STARTED')
        add(self.t_done - 0.1, 'MISSION_END', 'COMPLETED')
        return out

    def report(self):
        return {'config': {'n': self.n, 'tasks': [self.task], 'wave_s': self.wave_s, 'max_seconds': 120.0},
                'outcome': 'PREFLIGHT_REJECTED' if self.reject else 'COMPLETED',
                'stop_reason': self.reject or 'MISSION_COMPLETE', 'mission_seconds': round(self.t_done - PRE_S, 2),
                'events': self._events(self.duration), 'faults_logged': [],
                'phase_seconds': {'TAKEOFF': self.t_alt - self.t_arm, 'WAVE': self.wave_s}}


# ---------------------------------------------------------------------------------------------- live fixture feed
class FixtureFeed:
    """Plays a FixtureFlight in real time into a HwIngest (adapter --fixture). Loops with a pause after the end."""

    kind = 'fixture'

    def __init__(self, ingest, flight_kwargs=None, rate_hz=25.0, loop=True, stop_after_s=None):
        self.ingest, self.kw, self.rate, self.loop, self.stop_after = ingest, dict(flight_kwargs or {}), rate_hz, loop, stop_after_s
        self._stop = threading.Event()
        self._thread = None
        self.error = None

    def start(self):
        self._thread = threading.Thread(target=self._run, name='hw-fixture', daemon=True)
        self._thread.start()
        return None

    def alive(self):
        return self._thread is not None and self._thread.is_alive()

    def close(self):
        self._stop.set()

    def _run(self):
        start = time.time()
        f = FixtureFlight(epoch=start, **self.kw)
        k = 0
        while not self._stop.is_set():
            t = time.time() - f.epoch
            if self.stop_after is not None and time.time() - start > self.stop_after:
                self._stop.wait(0.5)                  # "stack stopped": nothing more arrives (stale test)
                continue
            if t > f.duration:
                if not self.loop:
                    return
                self._stop.wait(3.0)
                f = FixtureFlight(epoch=time.time(), **self.kw)
                continue
            for topic, kind, payload in f.tick(t):
                feed(self.ingest, topic, kind, payload)
            if k % 12 == 0:
                for topic, kind, payload in f.slow(t):
                    feed(self.ingest, topic, kind, payload)
            k += 1
            self._stop.wait(1.0 / self.rate)


def feed(ingest, topic, kind, payload):
    """One message in recorder form into the ingest (shared by the live fixture and the log replay)."""
    parts = topic.split('/')
    if kind == 'odom' or topic.endswith('/estimated_state'):
        p = payload.get('p') or []
        if len(p) >= 3 and payload.get('stamp') is not None:
            var = payload.get('var') or [0.0, 0.0, 0.0]
            sig = math.sqrt(max(float(var[0] or 0.0), 0.0)) if var else 0.0
            ingest.on_estimate(parts[2], odom_msg(float(payload['stamp']), p, sig))
        return
    if kind == 'traj' or topic == '/swarm/desired_trajectory':
        refs = {d: r.get('p') for d, r in (payload.get('refs') or {}).items() if r.get('p')}
        if refs and payload.get('stamp') is not None:
            ingest.on_reference(traj_msg(float(payload['stamp']), refs))
        return
    text = json.dumps(payload)
    if len(parts) == 4 and parts[1] == 'swarm' and parts[3] == 'telemetry':
        ingest.on_telemetry(parts[2], text)
    elif len(parts) == 4 and parts[1] == 'swarm' and parts[3] == 'estimator_health':
        ingest.on_health(parts[2], text)
    else:
        method = {'/swarm/plant_status': 'on_plant_status', '/swarm/mission_status': 'on_mission_status',
                  '/swarm/supervisor_status': 'on_supervisor_status', '/swarm/perception/status': 'on_perception_status',
                  '/swarm/perception/detections': 'on_detections', '/camera/rgbd/status': 'on_camera_status',
                  '/swarm/time_sync/status': 'on_time_sync'}.get(topic)
        if method:
            getattr(ingest, method)(text)


# ---------------------------------------------------------------------------------------------- fixture recordings
def write_recording(run_dir, *, with_cmd=True, with_detections=True, with_report=True, with_manifest=False,
                    truncate_at_s=None, gap=None, high_rate_hz=5.0, flight=None, physical=None, **flight_kwargs):
    """A run folder in the hw_recorder_node format (TEST DATA). `with_cmd=False` = an older recording without
    /swarm/desired_trajectory; `gap=(t0, t1)` = no estimate / telemetry lines in that window (recorder stalled).
    `flight` = a ready FixtureFlight (subclass) instead of FixtureFlight(**flight_kwargs); `physical` = marker ->
    hardware.yaml name for the manifest (default 'P<marker>')."""
    f = flight if flight is not None else FixtureFlight(**flight_kwargs)
    os.makedirs(run_dir, exist_ok=True)
    end = f.duration if truncate_at_s is None else min(f.duration, truncate_at_s)
    config = {'dry_run': f.dry_run, 'tasks': [f.task], 'hardware_config': 'config/hardware.yaml',
              'params_file': 'config/mission.yaml', 'command_delay_s': 0.06}
    manifest = None
    if with_manifest:
        manifest = {'schema': 'pluto-run-manifest/1', 'fixture': True, 'created': f.epoch,
                    'code': {'revision': 'fixture000', 'dirty': False},
                    'effective': {'task': f.task, 'waveSeconds': f.wave_s, 'wavePeriodS': 6.0, 'hoverHeightM': 1.0,
                                  'staggerS': f.stagger, 'dryRun': f.dry_run, 'arena': {'sizeX': 3.0, 'sizeY': 3.0}},
                    'camera': {'mode': 'd455_local', 'label': 'Native D455F RGB-D, tracker on this machine'},
                    'drones': [{'runId': d, 'markerId': f.markers[i],
                                'physical': (physical or {}).get(f.markers[i], f'P{f.markers[i]}')}
                               for i, d in enumerate(f.ids)]}
        config['manifest'] = manifest
    lines = [{'t': f.epoch - 0.5, 'topic': '/recorder/start',
              'data': {'wall_time': time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(f.epoch)), 'drones': f.ids,
                       'config': json.dumps(config)}}]
    step, k, t = 1.0 / high_rate_hz, 0, 0.0
    while t <= end:
        in_gap = gap is not None and gap[0] <= t < gap[1]
        for topic, kind, payload in f.tick(t):
            if in_gap and ('/estimated_state' in topic or '/telemetry' in topic):
                continue
            if topic == '/swarm/desired_trajectory' and not with_cmd:
                continue
            if topic == '/swarm/perception/detections' and not with_detections:
                continue
            lines.append({'t': round(f.epoch + t, 4), 'topic': topic, 'data': payload})
        if k % 5 == 0:
            for topic, kind, payload in f.slow(t):
                lines.append({'t': round(f.epoch + t, 4), 'topic': topic, 'data': payload})
        k += 1
        t += step
    if truncate_at_s is None:
        lines.append({'t': f.epoch + end + 0.1, 'topic': '/recorder/stop', 'data': {'lines': len(lines)}})
    with open(os.path.join(run_dir, 'record.jsonl'), 'w', encoding='utf-8') as fh:
        for ln in lines:
            fh.write(json.dumps(ln) + '\n')
        if truncate_at_s is not None:
            fh.write('{"t": 1, "topic": "/swarm/D1/tel')          # a line cut by a crash
    if with_report and truncate_at_s is None:
        with open(os.path.join(run_dir, f'mission_v4_n{f.n}_report.json'), 'w', encoding='utf-8') as fh:
            json.dump(f.report(), fh, indent=1)
    if manifest is not None:
        with open(os.path.join(run_dir, 'manifest.json'), 'w', encoding='utf-8') as fh:
            json.dump(manifest, fh, indent=1)
    return f
