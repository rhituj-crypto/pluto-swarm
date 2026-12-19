"""Turn simulator messages into timestamped samples for the browser. Pure Python: takes ROS message objects (or any
object with the same attributes) and JSON strings, so it is unit-tested without ROS.

Topic schemas (checked in this checkout, see the node files):
  /clock                         rosgraph_msgs/Clock                 plant: simulated time
  /swarm/<id>/ground_truth       nav_msgs/Odometry, frame map        plant truth, header.stamp = sim time
  /swarm/<id>/estimated_state    nav_msgs/Odometry, frame map        estimator, header.stamp = control time (sim + lead)
  /swarm/<id>/estimator_health   std_msgs/String JSON                status, age_s{xy,cam1,cam2,baro}, predicted_to_s
  /swarm/<id>/telemetry          std_msgs/String JSON                stamp, armed, link_ok (no RC packet for 0.25 s)
  /swarm/desired_trajectory      trajectory_msgs/MultiDOFJointTrajectory, stamp = execution time, one point per drone
  /swarm/mission_status          std_msgs/String JSON (executive)    phase, mission_t0, stamp, outcome, events[-12:]
  /swarm/supervisor_status       std_msgs/String JSON                stamp, swarm_mode, drone_mode, faults (cumulative)
  /swarm/plant_status            std_msgs/String JSON (0.5 s wall)   sim_time_s, achieved_real_time_factor,
                                                                     rc_transport_ms_mean/max, rc_packets_sent/lost
  /swarm/metrics                 std_msgs/String JSON (1 s)          tracking_rmse_m, gcs_rmse_m,
                                                                     minimum_true_separation_m (no stamp)
Every sample carries ROS time t [s] (simulated clock). Streams stay separate: truth, estimate and command are never
merged, so the browser can compare them at the same t.
"""
from __future__ import annotations

import json
import math
import threading

from . import repo  # noqa: F401
from swarm_v4.nodes.ros_helpers import odom_vectors, seconds
from swarm_v4.nodes.v4_common import read_traj_msg

MIN_DT = {'gt': 0.04, 'est': 0.04, 'cmd': 0.04, 'health': 0.1}   # stream decimation in ROS time (25 / 10 Hz)
LINK_REPEAT_S = 1.0

EXEC_FAULT = {'IDENTITY_MISMATCH', 'PLANNER_FAULT_HOLD', 'MISSION_TIME_LIMIT'}
EXEC_WARN = {'PLANNER_RECOVERY', 'LOCAL_RECOVERY_REPLAN_SAME_SLOTS', 'SLOW_LIFTOFF', 'TRANSITION_SETTLE_TIMEOUT',
             'PHASE_FAULT_ON', 'WAVE_RAMP_ADJUSTED'}
SUP_SEVERITY = {'INFO': 'info', 'WARN': 'warning', 'HOLD': 'fault', 'LAND': 'fault', 'DISARM': 'fault'}


def _r(x, nd=4):
    return None if x is None or not math.isfinite(x) else round(float(x), nd)


def _json(text):
    try:
        v = json.loads(text)
        return v if isinstance(v, dict) else None
    except (TypeError, ValueError):
        return None


class RunIngest:
    """All samples of one run, plus the pending batch for the next broadcast. Thread-safe."""

    STREAMS = ('gt', 'est', 'cmd', 'health', 'link')

    def __init__(self, run_id: str, drone_ids: list, faults: list | None = None):
        self.run_id = run_id
        self.ids = list(drone_ids)
        self.faults = list(faults or [])
        self.lock = threading.Lock()
        self.t0 = None                     # first simulated time seen in this run
        self.clock = None                  # newest simulated time
        self.mission_t0 = None
        self.phase = None
        self.outcome = None
        self.stop_reason = None
        self.swarm_mode = None
        self.all = self._empty()
        self.pending = self._empty()
        self._last_t = {}
        self._seen_exec = set()
        self._seen_sup = set()
        self._est_status = {}
        self._was_tracking = set()
        self._link = {}
        self._faults_scheduled = False
        self._mission_key = None
        self.messages = 0

    def _empty(self):
        return {**{s: {d: [] for d in self.ids} for s in self.STREAMS},
                'plant': [], 'metrics': [], 'mission': [], 'events': []}

    # ------------------------------------------------------------------ helpers
    def _keep(self, stream, d, t):
        k = (stream, d)
        last = self._last_t.get(k)
        if last is not None and 0 <= t - last < MIN_DT.get(stream, 0):
            return False
        self._last_t[k] = t
        return True

    def _add(self, stream, item, d=None):
        for store in (self.all, self.pending):
            (store[stream][d] if d is not None else store[stream]).append(item)

    def _event(self, t, code, severity, message, drone=None, phase=None, duration=None, source=None):
        e = {'t': _r(t, 3), 'code': code, 'severity': severity, 'message': message}
        if drone:
            e['droneId'] = drone
        if phase:
            e['phase'] = phase
        if duration:
            e['durationS'] = round(float(duration), 3)
        if source:
            e['source'] = source
        self._add('events', e)

    def _touch(self, t):
        self.messages += 1
        if t is None or not math.isfinite(t):
            return
        if self.t0 is None:
            self.t0 = t

    # ------------------------------------------------------------------ topics
    def on_clock(self, msg):
        t = seconds(msg.clock)
        with self.lock:
            self._touch(t)
            self.clock = t if self.clock is None else max(self.clock, t)

    def _odom(self, stream, d, msg):
        if d not in self.ids:
            return
        try:
            p, _v, sig_p, _sig_v = odom_vectors(msg)[:4]
        except ValueError:
            return
        t = seconds(msg.header.stamp)
        with self.lock:
            self._touch(t)
            if self._keep(stream, d, t):
                row = [_r(t, 3), _r(p[0]), _r(p[1]), _r(p[2])]
                if stream == 'est':
                    row.append(_r(sig_p))
                self._add(stream, row, d)

    def on_ground_truth(self, d, msg):
        self._odom('gt', d, msg)

    def on_estimate(self, d, msg):
        self._odom('est', d, msg)

    def on_reference(self, msg):
        out = read_traj_msg(msg)
        if out is None:
            return
        t, refs = out
        with self.lock:
            self._touch(t)
            for d, (p, _v, _a) in refs.items():
                if d in self.ids and self._keep('cmd', d, t):
                    self._add('cmd', [_r(t, 3), _r(p[0]), _r(p[1]), _r(p[2])], d)

    def on_health(self, d, text):
        h = _json(text)
        if h is None or d not in self.ids:
            return
        t = h.get('predicted_to_s')
        if t is None:
            return
        ages = h.get('age_s') or {}
        xy = ages.get('xy')
        z = [a for a in (ages.get('cam1'), ages.get('cam2'), ages.get('baro')) if a is not None]
        status = str(h.get('status', '?'))
        with self.lock:
            self._touch(t)
            prev = self._est_status.get(d)
            changed = prev is not None and prev != status
            if changed or self._keep('health', d, t):
                self._add('health', [_r(t, 3), status, _r(None if xy is None else xy * 1e3, 1),
                                     _r(min(z) * 1e3, 1) if z else None, _r(h.get('max_pos_sigma_m'))], d)
            if status == 'TRACKING':
                if prev is not None and prev != 'TRACKING' and d in self._was_tracking:
                    self._event(t, 'TRACKING_RESTORED', 'info', f'{d} estimator back to TRACKING (was {prev})', d,
                                source='estimator_health')
                self._was_tracking.add(d)
            elif changed and d in self._was_tracking:
                age = f', camera xy age {xy * 1e3:.0f} ms' if xy is not None else ''
                self._event(t, f'ESTIMATOR_{status}', 'warning', f'{d} estimator {status}{age}', d,
                            source='estimator_health')
            self._est_status[d] = status

    def on_telemetry(self, d, text):
        m = _json(text)
        if m is None or d not in self.ids or 'link_ok' not in m:
            return
        t = m.get('stamp')
        if t is None:
            return
        ok = bool(m['link_ok'])
        with self.lock:
            self._touch(t)
            prev = self._link.get(d)
            if prev is None or prev[0] != ok or t - prev[1] >= LINK_REPEAT_S:
                self._add('link', [_r(t, 3), ok], d)
                if prev is not None and prev[0] != ok:
                    self._event(t, 'RC_LINK_LOST' if not ok else 'RC_LINK_OK', 'warning' if not ok else 'info',
                                f'{d} RC link {"not OK (no packet delivered for 0.25 s)" if not ok else "OK again"}',
                                d, source='telemetry')
                self._link[d] = (ok, t)

    def on_mission_status(self, text):
        m = _json(text)
        if m is None:
            return
        t = m.get('stamp')
        with self.lock:
            self._touch(t)
            if m.get('mission_t0') is not None:
                self.mission_t0 = float(m['mission_t0'])
                self._schedule_faults()
            phase = m.get('phase')
            if phase and phase != self.phase:
                self.phase = phase
                self._event(t, 'PHASE', 'info', f'Phase {phase}', phase=phase, source='mission_status')
            outcome = m.get('outcome')
            if outcome != self.outcome or m.get('stop_reason') != self.stop_reason:
                self.outcome, self.stop_reason = outcome, m.get('stop_reason')
            if self._mission_changed(m):
                self._add('mission', [_r(t, 3), {'phase': phase, 'outcome': outcome, 'stopReason': self.stop_reason,
                                                  'task': m.get('task'), 'missionT0': self.mission_t0,
                                                  'swarmMode': m.get('swarm_mode')}])
            for ev in m.get('events') or []:
                try:
                    t_rel, kind, detail = float(ev[0]), str(ev[1]), str(ev[2])
                except (TypeError, ValueError, IndexError):
                    continue
                key = (round(t_rel, 3), kind, detail)
                if key in self._seen_exec:
                    continue
                self._seen_exec.add(key)
                ta = self.mission_t0 + t_rel if self.mission_t0 is not None else t
                if kind == 'MISSION_END':
                    sev = 'info' if str(detail).startswith('COMPLETED') else 'warning'
                else:
                    sev = 'fault' if kind in EXEC_FAULT else 'warning' if kind in EXEC_WARN else 'info'
                self._event(ta, kind, sev, f'{kind.replace("_", " ").capitalize()} {detail}'.strip(),
                            source='executive')

    def _mission_changed(self, m):
        key = (m.get('phase'), m.get('outcome'), m.get('swarm_mode'), self.mission_t0)
        if self._mission_key == key:
            return False
        self._mission_key = key
        return True

    def _schedule_faults(self):
        """Scenario faults are timed in seconds after MISSION_START: place them on the timeline once that is known."""
        if self._faults_scheduled or self.mission_t0 is None:
            return
        self._faults_scheduled = True
        for f in self.faults:
            t0, t1 = f.get('t0'), f.get('t1')
            if t0 is None:
                continue
            who = f.get('drone') or (f'{f.get("a")}<->{f.get("b")}' if f.get('a') else 'all')
            self._event(self.mission_t0 + float(t0), f'SCHEDULED_{str(f.get("kind", "fault")).upper()}', 'warning',
                        f'Scheduled fault {f.get("kind")} ({who})', None if who in ('all', None) else f.get('drone'),
                        duration=(float(t1) - float(t0)) if t1 is not None else None, source='scenario')

    def on_supervisor_status(self, text):
        m = _json(text)
        if m is None:
            return
        t = m.get('stamp')
        with self.lock:
            self._touch(t)
            mode = m.get('swarm_mode')
            if mode and mode != self.swarm_mode:
                if self.swarm_mode is not None:
                    self._event(t, f'SWARM_{mode}', 'info' if mode == 'CONTINUE' else 'warning',
                                f'Supervisor swarm mode {mode}', source='supervisor')
                self.swarm_mode = mode
            for f in m.get('faults') or []:
                try:
                    ft, drone, kind, sev, detail = f
                except (TypeError, ValueError):
                    continue
                key = (round(float(ft), 3), drone, kind, sev, detail)
                if key in self._seen_sup:
                    continue
                self._seen_sup.add(key)
                self._event(float(ft), kind, SUP_SEVERITY.get(str(sev), 'warning'),
                            f'{sev} {kind}: {detail}', drone if drone in self.ids else None, source='supervisor')

    def on_plant_status(self, text):
        m = _json(text)
        if m is None:
            return
        t = m.get('sim_time_s')
        with self.lock:
            if t is None:
                t = self.clock
            self._touch(t)
            if t is None:
                return
            self._add('plant', [_r(t, 3), {
                'achievedRtf': m.get('achieved_real_time_factor'), 'requestedRtf': m.get('real_time_factor'),
                'rcTransportMeanMs': m.get('rc_transport_ms_mean'), 'rcTransportMaxMs': m.get('rc_transport_ms_max'),
                'rcPacketsSent': m.get('rc_packets_sent'), 'rcPacketsLost': m.get('rc_packets_lost'),
                'model': m.get('model'), 'hardLandings': m.get('hard_landings')}])

    def on_metrics(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch(self.clock)
            if self.clock is None:
                return
            # /swarm/metrics has no stamp: aligned to the newest /clock at receipt (1 Hz aggregate)
            self._add('metrics', [_r(self.clock, 3), {
                'trackingRmseM': m.get('tracking_rmse_m'), 'maxPositionErrorM': m.get('max_position_error_m'),
                'gcsRmseM': m.get('gcs_rmse_m'), 'minSeparationM': m.get('minimum_true_separation_m'),
                'trackedSamples': m.get('tracked_samples'), 'phase': m.get('phase')}])

    # ------------------------------------------------------------------ output
    def mission_outcome(self):
        with self.lock:
            return (self.outcome, self.stop_reason) if self.phase == 'DONE' else None

    def _frame(self, store):
        return {'type': 'batch', 'runId': self.run_id, 't0': self.t0, 'clock': self.clock,
                'missionT0': self.mission_t0, **store}

    def take_batch(self):
        """Samples received since the last call, or None."""
        with self.lock:
            p = self.pending
            if not any(p[k] for k in ('plant', 'metrics', 'mission', 'events')) and \
                    not any(v for s in self.STREAMS for v in p[s].values()):
                return None
            self.pending = self._empty()
            return self._frame(p)

    def full_batch(self):
        """Everything of this run (for a browser that connects or reloads mid-run)."""
        with self.lock:
            return self._frame(json.loads(json.dumps(self.all)))
