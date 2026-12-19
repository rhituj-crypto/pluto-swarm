"""SYNTHETIC test feed (--test-feed): exercises the adapter and the browser on a machine WITHOUT ROS.

It replaces two things and nothing else:
  * the launch command -> a small Python process that prints like a launch and exits when the fake mission ends
    (so Start/Stop/process-group handling is the real code path), and
  * rclpy -> a thread that builds messages with the same attributes / JSON fields as the simulator topics and feeds
    them through the same RunIngest methods the ROS bridge calls.
The browser labels this source "Test feed (synthetic, no ROS)". It is NOT simulator output and proves nothing about
the simulator itself.
"""
from __future__ import annotations

import json
import math
import random
import sys
import threading
import time
from types import SimpleNamespace as NS

FAKE_LAUNCH = r'''
import sys, time
dur = float(sys.argv[1])
print("[test-feed] stand-in for ros2 launch swarm_v4 v4_mission.launch.py (no ROS on this machine)", flush=True)
for a in sys.argv[2:]:
    print("[test-feed] launch arg", a, flush=True)
t = time.time()
while time.time() - t < dur:
    time.sleep(0.2)
if dur < 0.5:
    print("[ERROR] [test-feed]: simulated launch failure", flush=True)
    sys.exit(1)
print("[test-feed] mission executive finished: shutting the simulation down", flush=True)
'''

PRE_S, TAKEOFF_S, STAGGER_S, SETTLE_S, ACQ_S, LAND_S = 2.0, 6.0, 1.0, 3.0, 3.0, 3.0
LEAD_S = 0.03


def _stamp(t):
    sec = math.floor(t)
    return NS(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1_000_000_000)


def _odom(t, p, sigma=0.0):
    cov = [0.0] * 36
    for i in range(3):
        cov[7 * i] = sigma * sigma
    return NS(header=NS(stamp=_stamp(t), frame_id='map'), child_frame_id='map',
              pose=NS(pose=NS(position=NS(x=p[0], y=p[1], z=p[2])), covariance=cov),
              twist=NS(twist=NS(linear=NS(x=0.0, y=0.0, z=0.0)), covariance=[0.0] * 36))


def _traj(t, ids, refs):
    z = NS(linear=NS(x=0.0, y=0.0, z=0.0))
    return NS(header=NS(stamp=_stamp(t), frame_id='map'), joint_names=list(ids),
              points=[NS(transforms=[NS(translation=NS(x=refs[d][0], y=refs[d][1], z=refs[d][2])) for d in ids],
                         velocities=[z] * len(ids), accelerations=[z] * len(ids), time_from_start=_stamp(0.0))])


class TestMission:
    """Commanded circle/line wave from the effective config, truth lagging it, estimate = truth + noise (+ faults)."""

    def __init__(self, config: dict, effective: dict):
        self.ids = config['droneIds']
        self.n = len(self.ids)
        self.cfg, self.eff = config, effective
        self.wave_s = float(config['waveSeconds'])
        self.mission_t0 = PRE_S
        self.t_takeoff = PRE_S
        self.t_settle = self.t_takeoff + TAKEOFF_S + STAGGER_S * (self.n - 1)
        self.t_acq = self.t_settle + SETTLE_S
        self.t_wave = self.t_acq + ACQ_S
        self.t_land = self.t_wave + self.wave_s
        self.t_done = self.t_land + LAND_S
        self.refused = str(config.get('launchArgs', {}).get('hide_camera', '')).lower() == 'true'
        if self.refused:
            self.t_done = PRE_S + 1.0
        self.faults = config.get('faults', [])

    def phase(self, t):
        if self.refused:
            return 'WAIT_SENSORS' if t < self.t_done else 'DONE'
        for name, start in (('DONE', self.t_done), ('LAND', self.t_land), ('WAVE', self.t_wave),
                            ('ACQUIRE', self.t_acq), ('SETTLE', self.t_settle), ('TAKEOFF', self.t_takeoff)):
            if t >= start:
                return name
        return 'WAIT_SENSORS'

    def slot(self, k, t):
        e, h = self.eff, self.eff['hoverHeightM']
        A, T = e['wave']['amplitudeM'], e['wave']['periodS']
        w = 0.0 if t < self.t_wave else min(1.0, (t - self.t_wave) / 3.0, max(0.0, (self.t_land - t) / 3.0))
        tw = max(0.0, t - self.t_wave)
        if 'circle' in self.cfg['tasks'] or self.cfg['tasks'] == ['hover']:
            c, r = e['circle']['centerXY'], e['circle']['radiusM']
            rot = 0.0
            if e['rotation']['periodS'] and t > self.t_wave:
                rot = -2 * math.pi * min(tw, self.wave_s) / e['rotation']['periodS']
            a = math.pi / 2 - 2 * math.pi * k / self.n + rot
            x, y = c[0] + r * math.cos(a), c[1] + r * math.sin(a)
            z = h + A * w * math.sin(2 * math.pi * tw / T - e['wave']['wavelengths'] * 2 * math.pi * k / self.n)
        else:
            c, s = e['line']['centerXY'], e['line']['spacingM']
            off = (k - (self.n - 1) / 2) * s
            x, y = (c[0], c[1] + off) if e['line']['axis'] == 'y' else (c[0] + off, c[1])
            z = h + A * w * math.sin(2 * math.pi * tw / T - 2 * math.pi * k / max(1, self.n))
        return x, y, z

    def command(self, k, t):
        x, y, z = self.slot(k, t)
        lift = self.t_takeoff + STAGGER_S * k
        if self.refused or t < lift:
            return x, y, 0.0
        if t < lift + TAKEOFF_S:
            f = (t - lift) / TAKEOFF_S
            return x, y, self.eff['hoverHeightM'] * f * f * (3 - 2 * f)
        if t >= self.t_land:
            return x, y, max(0.0, self.eff['hoverHeightM'] - 0.5 * (t - self.t_land))
        return x, y, z

    def occluded(self, d, t):
        for f in self.faults:
            if f.get('kind') in ('marker_occlusion', 'camera_blackout') and f.get('drone', d) in (d, 'all'):
                if self.mission_t0 + f['t0'] <= t <= self.mission_t0 + f['t1']:
                    return self.mission_t0 + f['t0']
        return None

    def link_down(self, d, t):
        return any(f.get('kind') == 'rc_blackout' and f.get('drone') in (d, 'all')
                   and self.mission_t0 + f['t0'] <= t <= self.mission_t0 + f['t1'] for f in self.faults)


class TestFeed:
    kind = 'test'

    def __init__(self, process):
        self.process = process
        self.ingest = None
        self._thread = None
        self._run = None
        self.error = None

    def start(self):
        return None

    def alive(self):
        return True

    def close(self):
        self._run = None

    def launch_argv(self, plan) -> list:
        """Stand-in process: lives as long as the synthetic mission (at the requested speed) plus the 3 s exit delay."""
        m = TestMission(plan.config, plan.effective)
        dur = 0.2 if plan.config.get('scenario') == '__fail__' else (m.t_done / plan.config['speed'] + 3.0)
        return [sys.executable, '-u', '-c', FAKE_LAUNCH, f'{dur:.2f}', *plan.argv[4:]]

    def attach(self, ingest, plan=None):
        self.ingest = ingest
        if plan is None or plan.config.get('scenario') == '__fail__':
            return
        token = object()
        self._run = token
        self._thread = threading.Thread(target=self._loop, args=(token, ingest, plan), daemon=True)
        self._thread.start()

    def detach(self):
        self._run = None
        self.ingest = None

    def _loop(self, token, ing, plan):
        m = TestMission(plan.config, plan.effective)
        speed = float(plan.config['speed'])
        rng = random.Random(int(plan.config['seed']))
        ids, dt = m.ids, 0.02
        t_sim, wall0 = 0.0, time.monotonic()
        events, last = [], {'status': -1.0, 'plant': -1.0, 'metrics': -1.0, 'tel': -1.0}
        noise = {d: [0.0] * 6 for d in ids}
        sq = {'trk': 0.0, 'est': 0.0, 'n': 0}
        min_sep = math.inf
        sent, phase_prev = 0, None
        # attach() happens just before the process starts (so no early message is lost): wait for it
        deadline = time.monotonic() + 5.0
        while self._run is token and not (self.process.active() and self.process.run_id == ing.run_id):
            if time.monotonic() > deadline:
                return
            time.sleep(0.02)
        wall0 = time.monotonic()
        while self._run is token and self.process.active():
            target = (time.monotonic() - wall0) * speed
            if t_sim > target:
                time.sleep(0.005)
                continue
            t_sim += dt
            t = t_sim
            ing.on_clock(NS(clock=_stamp(t)))
            truths, refs = {}, {}
            for k, d in enumerate(ids):
                nz = noise[d]
                for i in range(6):
                    nz[i] = 0.97 * nz[i] + rng.gauss(0, 0.0025)
                c = m.command(k, t)
                lag = m.command(k, max(0.0, t - 0.18))
                tr = (lag[0] + nz[0], lag[1] + nz[1], max(0.0, lag[2] + nz[2]))
                truths[d], refs[d] = tr, c
                ing.on_ground_truth(d, _odom(t, tr))
                occ = m.occluded(d, t)
                drift = 0.0 if occ is None else (t - occ)
                est = (tr[0] + nz[3] * 0.6 + 0.12 * drift, tr[1] + nz[4] * 0.6 - 0.08 * drift, tr[2] + nz[5] * 0.5)
                ing.on_estimate(d, _odom(t + LEAD_S, est, sigma=0.01 + 0.2 * drift))
                age = (0.025 + rng.random() * 0.03) + drift
                ing.on_health(d, json.dumps({
                    'drone_id': d, 'status': 'PREDICTED' if occ is not None else 'TRACKING', 'flight_ready': occ is None,
                    'age_s': {'xy': age, 'cam1': age, 'cam2': None, 'baro': 0.02}, 'max_pos_sigma_m': 0.01 + 0.2 * drift,
                    'predicted_to_s': t + LEAD_S, 'source': 'TEST_FEED'}))
                if t >= m.t_takeoff + 1.0 and m.phase(t) not in ('DONE',):
                    sq['trk'] += sum((a - b) ** 2 for a, b in zip(tr, c))
                    sq['est'] += sum((a - b) ** 2 for a, b in zip(tr, est))
                    sq['n'] += 1
            if not m.refused:
                ing.on_reference(_traj(t + LEAD_S, ids, refs))
            pts = list(truths.values())
            for i in range(len(pts)):
                for j in range(i + 1, len(pts)):
                    if pts[i][2] > 0.2 and pts[j][2] > 0.2:
                        min_sep = min(min_sep, math.dist(pts[i], pts[j]))
            if t - last['tel'] >= 0.1:
                last['tel'] = t
                for d in ids:
                    ing.on_telemetry(d, json.dumps({'drone_id': d, 'stamp': t, 'armed': m.phase(t) not in
                                                    ('WAIT_SENSORS', 'DONE'), 'link_ok': not m.link_down(d, t)}))
            ph = m.phase(t)
            if ph != phase_prev:
                rel = round(t - m.mission_t0, 3)
                if ph == 'TAKEOFF':
                    events += [(0.0, 'MISSION_START', ''), (0.0, 'ARM_AFTER_PREFLIGHT', '')]
                elif ph == 'SETTLE':
                    events.append((rel, 'ALTITUDE_REACHED', 'all drones'))
                elif ph == 'ACQUIRE':
                    events += [(rel, 'PLANNING_STARTED', ''), (rel, 'HUNGARIAN_PLAN_ACCEPTED', 'test feed')]
                elif ph == 'WAVE':
                    events.append((rel, 'WAVE_STARTED', plan.config['formation']))
                elif ph == 'LAND':
                    events += [(rel, 'WAVE_STOP_REQUESTED', ''), (rel, 'LANDING_STARTED', '')]
                elif ph == 'DONE':
                    events.append((rel, 'MISSION_END', 'PREFLIGHT_REJECTED PREFLIGHT_CAMERA_DARK' if m.refused
                                   else 'COMPLETED '))
                phase_prev = ph
            if t - last['status'] >= 0.1:
                last['status'] = t
                outcome = ('PREFLIGHT_REJECTED' if m.refused else 'COMPLETED') if ph == 'DONE' else 'RUNNING'
                ing.on_mission_status(json.dumps({
                    'phase': ph, 'mission_t0': None if m.refused else m.mission_t0, 'stamp': t,
                    't_rel': round(t - m.mission_t0, 3), 'task': plan.config['tasks'][0], 'tasks': plan.config['tasks'],
                    'outcome': outcome, 'stop_reason': 'PREFLIGHT_CAMERA_DARK' if m.refused and ph == 'DONE' else None,
                    'swarm_mode': 'CONTINUE', 'events': events[-12:]}))
                ing.on_supervisor_status(json.dumps({'stamp': t, 'swarm_mode': 'CONTINUE',
                                                     'drone_mode': {d: 'OK' for d in ids}, 'faults': []}))
            if t - last['plant'] >= 0.5:
                last['plant'] = t
                sent += 25 * len(ids)
                ing.on_plant_status(json.dumps({'sim_time_s': t, 'real_time_factor': speed,
                                                'achieved_real_time_factor': round(speed * 0.97, 3),
                                                'rc_transport_ms_mean': round(30 + rng.random() * 2, 1),
                                                'rc_transport_ms_max': round(42 + rng.random() * 6, 1),
                                                'rc_packets_sent': sent, 'rc_packets_lost': 0,
                                                'model': 'TEST FEED (synthetic, no physics)'}))
            if t - last['metrics'] >= 1.0:
                last['metrics'] = t
                n = sq['n']
                ing.on_metrics(json.dumps({'phase': ph, 'tracking_rmse_m': math.sqrt(sq['trk'] / n) if n else None,
                                           'gcs_rmse_m': math.sqrt(sq['est'] / n) if n else None,
                                           'minimum_true_separation_m': None if min_sep == math.inf else min_sep,
                                           'tracked_samples': n, 'simulation_only': True}))
            if ph == 'DONE' and t > m.t_done + 0.5:
                break
