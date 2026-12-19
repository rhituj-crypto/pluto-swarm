"""Hardware topics -> browser samples (Step 3). Pure Python, no ROS import: unit-tested with fixtures.

Topic schemas, checked in this checkout (src/swarm_v4/swarm_v4/nodes):
  /swarm/<D>/estimated_state   nav_msgs/Odometry                estimator_node / rgb_estimator_node, stamp = system time
  /swarm/<D>/estimator_health  String JSON                      status, age_s{xy,cam1,cam2,baro}, max_pos_sigma_m
  /swarm/<D>/telemetry         String JSON (pluto_bridge_node)  stamp, armed (PRETENDED in a dry run), fw_armed (what the
                               flight controller reports), link_ok, connected, link_rtt_s, battery_v_per_cell(_smoothed),
                               rc_sent = raw channels [roll, pitch, THROTTLE, yaw] actually sent, state, latch, dry_run
  /swarm/desired_trajectory    MultiDOFJointTrajectory          supervisor-commanded targets, one point per drone
  /swarm/plant_status          String JSON (bridge)             dry_run, links{D: rtt_ms, state, ...}, heading{D},
                               acc_calibration{D: state, ready, reason}, rc_would_send{D: [roll, pitch, throttle, yaw]}
                               (dry run: what WOULD be sent; nothing is sent)
  /swarm/mission_status        String JSON (executive)          phase, outcome, stop_reason, task(s), events[-12:]
  /swarm/supervisor_status     String JSON                      swarm_mode, drone_mode{D}, faults
  /swarm/perception/status     String JSON                      ready, reason, frames, detections, source
  /swarm/perception/detections String JSON                      detections[{drone_id, marker_id, ...}]
  /camera/rgbd/status          String JSON                      calibrated, camera_hz, frames, source
  /swarm/time_sync/status      String JSON (clock_sync_node)    synced, reason, drones
Run ids (the D in the topic names) are the ids of THIS run: after drones:=m3,m1 run D1 is the drone with marker 3.
The detections carry (drone_id, marker_id), so the marker behind each run id is taken from the data, not assumed.

Lift-off: no topic reports a per-drone lift-off. Shown only from executive events: SLOW_LIFTOFF names the drones that
rose late, ALTITUDE_REACHED is swarm-wide, IDENTITY_MISMATCH names a wrong riser. Never inferred from height here.
"""
from __future__ import annotations

import json
import math
import re
import threading
import time
from collections import deque

from . import repo  # noqa: F401
from swarm_v4.nodes.ros_helpers import odom_vectors, seconds
from swarm_v4.nodes.v4_common import read_traj_msg

RUN_IDS = ('D1', 'D2', 'D3', 'D4')            # hardware_mission.launch.py HARDWARE_MAX_DRONES = 4
MIN_DT = {'est': 0.04, 'cmd': 0.04, 'tel': 0.1, 'health': 0.1}
STATUS_TOPICS = ('plant', 'mission', 'supervisor', 'perception', 'camera', 'timeSync')
DET_WINDOW_S = 2.0
EXEC_FAULT = {'IDENTITY_MISMATCH', 'PLANNER_FAULT_HOLD', 'MISSION_TIME_LIMIT'}
EXEC_WARN = {'PLANNER_RECOVERY', 'LOCAL_RECOVERY_REPLAN_SAME_SLOTS', 'SLOW_LIFTOFF', 'TRANSITION_SETTLE_TIMEOUT',
             'PHASE_FAULT_ON', 'WAVE_RAMP_ADJUSTED'}
SUP_SEVERITY = {'INFO': 'info', 'WARN': 'warning', 'HOLD': 'fault', 'LAND': 'fault', 'DISARM': 'fault'}
_RUN_ID_RE = re.compile(r"\bD[1-9]\b")


def _r(x, nd=4):
    try:
        return None if x is None or not math.isfinite(float(x)) else round(float(x), nd)
    except (TypeError, ValueError):
        return None


def _json(text):
    try:
        v = json.loads(text)
        return v if isinstance(v, dict) else None
    except (TypeError, ValueError):
        return None


class HwIngest:
    """Samples + latest status of the hardware stack. Thread-safe; the clock is the hardware's system time."""

    STREAMS = ('est', 'cmd', 'tel', 'health')

    def __init__(self, source: str = 'ros', wall=time.time):
        self.source = source                      # 'ros' | 'fixture'
        self.wall = wall
        self.lock = threading.Lock()
        self.t0 = None
        self.clock = None
        self.all = self._empty()
        self.pending = self._empty()
        self.status = {}                          # topic -> latest decoded summary
        self.last_rx = {}                         # topic key -> wall time of the newest message
        self.dry_run = None                       # from telemetry / plant_status; None = not reported yet
        self.markers = {}                         # run id -> marker id seen in /swarm/perception/detections
        self._det = {d: deque() for d in RUN_IDS}
        self._last_t = {}
        self._seen_exec = set()
        self._seen_sup = set()
        self._est_status = {}
        self._link = {}
        self._phase = None
        self._mission_t0 = None
        self._armed = {}                  # run id -> (fw_armed, bridge armed) of the newest telemetry
        self.liftoff = {}                         # run id -> {'kind', 't', 'detail'} from executive events
        self.at_altitude = None                   # t of ALTITUDE_REACHED (swarm-wide)
        self.messages = 0

    def _empty(self):
        return {**{s: {d: [] for d in RUN_IDS} for s in self.STREAMS}, 'events': []}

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

    def _event(self, t, code, severity, message, drone=None, source=None):
        e = {'t': _r(t, 3), 'code': code, 'severity': severity, 'message': message}
        if drone:
            e['droneId'] = drone
        if source:
            e['source'] = source
        self._add('events', e)

    def _touch(self, key, t=None):
        self.messages += 1
        self.last_rx[key] = self.wall()
        if t is not None and math.isfinite(t):
            if self.t0 is None:
                self.t0 = t
            self.clock = t if self.clock is None else max(self.clock, t)

    def _set_dry(self, v):
        if isinstance(v, bool):
            self.dry_run = v

    # ------------------------------------------------------------------ per-drone topics
    def on_estimate(self, d, msg):
        if d not in RUN_IDS:
            return
        try:
            p, _v, sig_p, _ = odom_vectors(msg)[:4]
        except ValueError:
            return
        t = seconds(msg.header.stamp)
        with self.lock:
            self._touch(f'est/{d}', t)
            if self._keep('est', d, t):
                self._add('est', [_r(t, 3), _r(p[0]), _r(p[1]), _r(p[2]), _r(sig_p)], d)

    def on_reference(self, msg):
        out = read_traj_msg(msg)
        if out is None:
            return
        t, refs = out
        with self.lock:
            self._touch('cmd', t)
            for d, (p, _v, _a) in refs.items():
                if d in RUN_IDS and self._keep('cmd', d, t):
                    self._add('cmd', [_r(t, 3), _r(p[0]), _r(p[1]), _r(p[2])], d)

    def on_health(self, d, text):
        h = _json(text)
        if h is None or d not in RUN_IDS:
            return
        t = h.get('predicted_to_s') or h.get('stamp')
        ages = h.get('age_s') or {}
        xy = ages.get('xy')
        z = [a for a in (ages.get('cam1'), ages.get('cam2'), ages.get('baro')) if a is not None]
        status = str(h.get('status', '?'))
        with self.lock:
            self._touch(f'health/{d}', t)
            if t is None:
                return
            prev = self._est_status.get(d)
            if prev != status or self._keep('health', d, t):
                self._add('health', [_r(t, 3), status, _r(None if xy is None else xy * 1e3, 1),
                                     _r(min(z) * 1e3, 1) if z else None, _r(h.get('max_pos_sigma_m'))], d)
            if prev is not None and prev != status:
                self._event(t, f'ESTIMATOR_{status}', 'info' if status == 'TRACKING' else 'warning',
                            f'{d} estimator {prev} -> {status}', d, 'estimator_health')
            self._est_status[d] = status

    def on_telemetry(self, d, text):
        m = _json(text)
        if m is None or d not in RUN_IDS:
            return
        t = m.get('stamp')
        if t is None:
            return
        t = float(t)
        sent = m.get('rc_sent') or None
        thr = sent[2] if isinstance(sent, list) and len(sent) >= 3 else None
        rtt = m.get('link_rtt_s')
        v = m.get('battery_v_per_cell')
        ok = bool(m.get('link_ok'))
        with self.lock:
            self._touch(f'tel/{d}', t)
            self._set_dry(m.get('dry_run'))
            self._armed[d] = (m.get('fw_armed'), bool(m.get('armed')))
            if self._keep('tel', d, t):
                # [t, V/cell, V/cell smoothed, throttle sent, rtt ms, link_ok, armed (bridge), fw_armed, state]
                self._add('tel', [_r(t, 3), _r(v, 3), _r(m.get('battery_v_per_cell_smoothed'), 3), _r(thr, 0),
                                  _r(None if rtt is None else rtt * 1e3, 1), ok, bool(m.get('armed')),
                                  m.get('fw_armed'), m.get('state'), m.get('latch')], d)
            prev = self._link.get(d)
            if prev is not None and prev != ok:
                self._event(t, 'RC_LINK_OK' if ok else 'RC_LINK_LOST', 'info' if ok else 'warning',
                            f'{d} link {"OK again" if ok else "not OK (no reply for link_ok_timeout_s)"}', d, 'telemetry')
            self._link[d] = ok

    # ------------------------------------------------------------------ swarm topics
    def on_plant_status(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch('plant')
            self._set_dry(m.get('dry_run'))
            links = m.get('links') or {}
            would = m.get('rc_would_send') or {}
            self.status['plant'] = {
                'dryRun': m.get('dry_run'), 'model': m.get('model'), 'allLinksOk': m.get('all_links_ok'),
                'links': {d: {k: v.get(k) for k in ('state', 'connected', 'link_ok', 'latch', 'fw_armed', 'rtt_ms',
                                                    'voltage_v', 'rc_age_s', 'reconnects', 'last_error')}
                          for d, v in links.items() if isinstance(v, dict)},
                'heading': m.get('heading') or {},
                'accCalibration': m.get('acc_calibration') or {},
                # dry run: [roll, pitch, throttle, yaw] that WOULD be sent (nothing is sent)
                'wouldSendThrottle': {d: (r[2] if isinstance(r, list) and len(r) >= 3 else None)
                                      for d, r in would.items()} if isinstance(would, dict) else {},
                'rcPacketsSent': m.get('rc_packets_sent'), 'rcPacketsLost': m.get('rc_packets_lost')}

    def on_mission_status(self, text):
        m = _json(text)
        if m is None:
            return
        t = m.get('stamp')
        with self.lock:
            self._touch('mission', t)
            if m.get('mission_t0') is not None:
                self._mission_t0 = float(m['mission_t0'])
            self.status['mission'] = {k2: m.get(k) for k, k2 in (
                ('phase', 'phase'), ('controller_phase', 'controllerPhase'), ('outcome', 'outcome'),
                ('stop_reason', 'stopReason'), ('task', 'task'), ('tasks', 'tasks'), ('swarm_mode', 'swarmMode'),
                ('planner_status', 'plannerStatus'), ('t_rel', 'tRel'))}
            phase = m.get('phase')
            if phase and phase != self._phase:
                self._phase = phase
                self._event(t, 'PHASE', 'info', f'Phase {phase}', source='mission_status')
            for ev in m.get('events') or []:
                try:
                    t_rel, kind, detail = float(ev[0]), str(ev[1]), str(ev[2])
                except (TypeError, ValueError, IndexError):
                    continue
                key = (round(t_rel, 3), kind, detail)
                if key in self._seen_exec:
                    continue
                self._seen_exec.add(key)
                ta = self._mission_t0 + t_rel if self._mission_t0 is not None else t
                if kind == 'MISSION_END':
                    sev = 'info' if detail.startswith('COMPLETED') else 'warning'
                else:
                    sev = 'fault' if kind in EXEC_FAULT else 'warning' if kind in EXEC_WARN else 'info'
                drones = sorted(set(_RUN_ID_RE.findall(detail)))
                if kind == 'SLOW_LIFTOFF':
                    for d in drones:
                        self.liftoff[d] = {'kind': 'SLOW_LIFTOFF', 't': _r(ta, 3), 'detail': detail}
                elif kind == 'IDENTITY_MISMATCH':
                    for d in drones:
                        self.liftoff[d] = {'kind': 'IDENTITY_MISMATCH', 't': _r(ta, 3), 'detail': detail}
                elif kind == 'ALTITUDE_REACHED':
                    self.at_altitude = _r(ta, 3)
                self._event(ta, kind, sev, f'{kind.replace("_", " ").capitalize()} {detail}'.strip(),
                            drones[0] if len(drones) == 1 else None, 'executive')
            outcome = m.get('outcome')
            if outcome == 'PREFLIGHT_REJECTED' and ('PREFLIGHT', m.get('stop_reason')) not in self._seen_exec:
                self._seen_exec.add(('PREFLIGHT', m.get('stop_reason')))
                self._event(t, 'PREFLIGHT_REJECTED', 'fault', f'Preflight rejected: {m.get("stop_reason")}',
                            source='executive')

    def on_supervisor_status(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch('supervisor', m.get('stamp'))
            self.status['supervisor'] = {'swarmMode': m.get('swarm_mode'), 'droneMode': m.get('drone_mode') or {},
                                         'waitingForEstimates': m.get('waiting_for_estimates')}
            for f in m.get('faults') or []:
                try:
                    ft, drone, kind, sev, detail = f
                except (TypeError, ValueError):
                    continue
                key = (round(float(ft), 3), drone, kind, sev, detail)
                if key in self._seen_sup:
                    continue
                self._seen_sup.add(key)
                self._event(float(ft), kind, SUP_SEVERITY.get(str(sev), 'warning'), f'{sev} {kind}: {detail}',
                            drone if drone in RUN_IDS else None, 'supervisor')

    def on_perception_status(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch('perception')
            self.status['perception'] = {k2: m.get(k) for k, k2 in (
                ('ready', 'ready'), ('reason', 'reason'), ('error', 'error'), ('frames', 'frames'),
                ('detections', 'detections'), ('source', 'source'), ('calibration', 'calibration'),
                ('capture_to_detection_ms_mean', 'latencyMsMean'), ('capture_to_detection_ms_p95', 'latencyMsP95'))}

    def on_camera_status(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch('camera')
            self.status['camera'] = {k2: m.get(k) for k, k2 in (
                ('calibrated', 'calibrated'), ('camera_hz', 'hz'), ('frames', 'frames'), ('dropped', 'dropped'),
                ('source', 'source'))}

    def on_time_sync(self, text):
        m = _json(text)
        if m is None:
            return
        with self.lock:
            self._touch('timeSync', m.get('stamp'))
            self.status['timeSync'] = {'synced': m.get('synced'), 'reason': m.get('reason'),
                                       'drones': m.get('drones') or {}}

    def on_detections(self, text):
        m = _json(text)
        if m is None:
            return
        now = self.wall()
        with self.lock:
            self._touch('detections')
            for det in m.get('detections') or []:
                d = det.get('drone_id')
                if d not in RUN_IDS:
                    continue
                if det.get('marker_id') is not None:
                    self.markers[d] = int(det['marker_id'])
                self._det[d].append(now)

    # ------------------------------------------------------------------ output
    def control_view(self):
        """Phase / outcome / ARMED drones for the run control (hw_control.py). Armed = firmware flag when known, else
        the bridge flag; in a dry run the bridge only pretends, so nothing counts as armed there."""
        with self.lock:
            mis = self.status.get('mission') or {}
            armed = []
            for d, (fw, br) in sorted(self._armed.items()):
                if fw is True or (fw is None and br and self.dry_run is False):
                    armed.append(d)
            return {'phase': mis.get('phase'), 'outcome': mis.get('outcome'), 'stopReason': mis.get('stopReason'),
                    'armed': armed, 'dryRun': self.dry_run,
                    'missionRxWall': self.last_rx.get('mission')}

    def _ages(self, now):
        return {k: round(now - v, 2) for k, v in self.last_rx.items()}

    def snapshot(self):
        """Latest status for the heartbeat (1 Hz): topic ages, per-drone detection rate, labels."""
        now = self.wall()
        with self.lock:
            rates = {}
            for d, q in self._det.items():
                while q and now - q[0] > DET_WINDOW_S:
                    q.popleft()
                rates[d] = round(len(q) / DET_WINDOW_S, 1)
            return {'type': 'hwstatus', 'wall': now, 'source': self.source, 'dryRun': self.dry_run,
                    't0': self.t0, 'clock': self.clock, 'ages': self._ages(now), 'status': json.loads(
                        json.dumps(self.status, default=str)), 'markers': dict(self.markers), 'detectionHz': rates,
                    'liftoff': dict(self.liftoff), 'atAltitude': self.at_altitude, 'messages': self.messages}

    def _frame(self, store):
        return {'type': 'hwbatch', 'source': self.source, 't0': self.t0, 'clock': self.clock, **store}

    def take_batch(self):
        with self.lock:
            p = self.pending
            if not p['events'] and not any(v for s in self.STREAMS for v in p[s].values()):
                return None
            self.pending = self._empty()
            return self._frame(p)

    def full_batch(self):
        with self.lock:
            return self._frame(json.loads(json.dumps(self.all)))
