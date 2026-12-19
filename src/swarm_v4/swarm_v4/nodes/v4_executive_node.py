#!/usr/bin/env python3
"""v4 end-to-end mission executive ROS 2 node.

WHAT THIS FILE DOES:
  Coordinates the full mission lifecycle for a multi-quadrotor swarm from ground start to landing:
  WAIT_SENSORS -> DISCOVER -> TAKEOFF -> SETTLE -> PLAN -> ACQUIRE -> WAVE -> TRANSITION -> LAND -> DONE.

HOW IT WORKS:
  1. Preflight Ground Discovery (DISCOVER):
     - Verifies stable detection of all optical markers across consecutive frames, checks initial
       ground spacing (> 0.84 m), bounding box geometry, and ground contact altitude.
  2. Staggered Takeoff & Identity Verification (TAKEOFF / SETTLE):
     - Arms drones one-by-one with staggered delays; correlates commanded drone radio IDs with
       visually observed vertical lift (`IdentityMonitor`) to prevent drone identity swaps.
  3. Formation Planning & Transitions (PLAN / ACQUIRE / TRANSITION):
     - Offloads Hungarian slot optimization and 3D A* obstacle avoidance routing to worker threads
       while holding position references. Executes smooth quintic transit trajectories.
  4. Synchronized Travelling Wave (WAVE):
     - Drives coordinated sinusoidal vertical wave motion with local phase recovery.
  5. Supervisory Interfacing & Landing:
     - Coordinates with the independent `v4_supervisor_node` for graded fault containment (HOLD / LAND).
     - Commands synchronized landing and touchdown motor disarming.
"""
import json
import math
import os
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.state_layer import rgbd_perception as P
from swarm_v4.simulation.marker_vision import CameraConfig
from swarm_v4.params import load_params, mission_planner_kwargs, check_mission, takeoff as params_takeoff, \
    start_area, summary as params_summary, mission_timing as params_mission_timing, \
    timing_summary as params_timing_summary
from .v4_common import EstimateCache, make_traj_msg, json_msg, parse_faults
from swarm_v4.swarm_size import check_drone_count, min_pairwise_distance

FLYING_PHASES = ('TAKEOFF', 'SETTLE', 'PLAN', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION')


# Evaluates vertical trapezoidal climb velocity and acceleration profile for smooth takeoff.
def takeoff_profile(tau, zf, vmax, amax=0.4):
    """executive.Mission._takeoff_profile: trapezoidal climb, (z, vz, az) after tau s, ends at zf at rest."""
    ta = vmax / amax
    da = 0.5 * amax * ta * ta
    if 2 * da >= zf:
        ta = math.sqrt(zf / amax)
        vmax = amax * ta
        da = 0.5 * amax * ta * ta
    tc = (zf - 2 * da) / vmax
    T = 2 * ta + tc
    if tau <= 0:
        return 0.0, 0.0, amax
    if tau < ta:
        return 0.5 * amax * tau * tau, amax * tau, amax
    if tau < ta + tc:
        return da + vmax * (tau - ta), vmax, 0.0
    if tau < T:
        r = T - tau
        return zf - 0.5 * amax * r * r, amax * r, -amax
    return zf, 0.0, 0.0


def profile_time_at(z, zf, vmax, amax):
    """Inverse of takeoff_profile: seconds into the climb at which the reference reaches height z."""
    lo, hi = 0.0, 60.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if takeoff_profile(mid, zf, vmax, amax)[0] < z:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def resume_ramp_start(now, hold_t0, t_start, z_now, zf, vmax, amax):
    """New take-off ramp start time for one drone when TAKEOFF / SETTLE resumes after a supervisor HOLD.

    2026-12-01 19:3x (on request, fix a): the ramp used to restart from the drone's CURRENT height. A drone still on the
    floor went back to the bottom of its ramp, and with the -20 offset + ground effect it stayed there (marker 3 at
    0-0.23 m for 13-17 s, live_20261201_192120 / 192212). Now the reference resumes at the HIGHER of the drone's height and
    the ramp height it had when the hold began; a drone that had not started its ramp yet keeps its stagger.
    hold_t0 None (hold start unknown) = the old behaviour.
    """
    tau_z = profile_time_at(max(0.0, float(z_now)), zf, vmax, amax)
    if hold_t0 is None:
        return now - tau_z
    if t_start > hold_t0:                       # not started when the hold began: shift by the hold length
        return t_start + (now - hold_t0)
    return now - max(tau_z, hold_t0 - t_start)


def acc_calibration_check(plant_status, ids):
    """(ready, failure text or None, waiting text) for the hardware bridge's accelerometer calibration.

    plant_status without 'acc_calibration' (simulated plant, older bridge) has nothing to wait for. A drone missing
    from it is waited for; any FAILED drone rejects the preflight.
    """
    ac = plant_status.get('acc_calibration') if isinstance(plant_status, dict) else None
    if not isinstance(ac, dict):
        return True, None, ''
    entry = {d: ac.get(d) if isinstance(ac.get(d), dict) else {} for d in ids}
    failed = [f"{d}: {e.get('reason')}" for d, e in entry.items() if e.get('state') == 'FAILED']
    waiting = [f"{d} {e.get('state') or 'NO_STATUS'}: {e.get('reason')}" for d, e in entry.items() if not e.get('ready')]
    return not waiting, ('; '.join(failed) or None), '; '.join(waiting)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from trajectory_msgs.msg import MultiDOFJointTrajectory

    rclpy.init(args=args)

    class V4ExecutiveNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_executive')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('tasks', ['circle']), ('wave_seconds', 10.0),
                         ('max_seconds', 180.0), ('rate_hz', 50.0), ('command_delay_s', 0.03),
                         ('takeoff_stagger_s', 0.60), ('takeoff_speed_mps', 0.30), ('min_start_sep_m', 0.84),
                         ('preflight_timeout_s', 3.0), ('preflight_frames', 5),
                         ('camera_height_m', 5.01), ('hfov_deg', 100.0), ('report_dir', ''),
                         ('autostart', True), ('startup_settle_s', 2.0), ('faults_json', ''),
                         ('params_file', ''),   # '' = config/mission.yaml (swarm_v4/params.py)
                         # the GCS clock must be synchronised with every drone (clock_sync_node) before the
                         # mission starts and before arming
                         ('require_clock_sync', True),
                         # hardware: the real marker side and a preflight sigma gate that fits a webcam
                         # (defaults = the simulator's values)
                         ('marker_side_m', float(P.MARKER_SIDE_M)), ('preflight_max_sigma_m', 0.025),
                         ('preflight_ground_tol_m', 0.08), ('image_width', 1280), ('image_height', 960),
                         # which position-sigma axes the planner's separation margins use: 'xyz' (default, unchanged)
                         # or 'xy' (RGB-only camera: height is baro-anchored and noisier than x/y, but pair separation
                         # is a horizontal quantity)
                         ('planner_sigma_axes', 'xyz'),
                         # plan / transition / recovery re-plan in a child PROCESS instead of a thread (sim launch: on;
                         # default off = hardware unchanged). See planner/process_job.py (tag scale, 2026-12-05)
                         ('planner_process', False),
                         # >= 0: exit this node that many seconds (wall clock) after MISSION_END and the report; the
                         # sim launch then shuts the whole simulation down (2026-12-06, tag autoexit). Default -1 =
                         # keep running (hardware unchanged)
                         ('exit_after_done_s', -1.0)]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.exit_after_done_s = float(g('exit_after_done_s'))
            self.exit_timer = None
            self.ids = sorted(g('drone_ids'))
            self.n = check_drone_count(len(self.ids), 'v4_executive_node')
            self.tasks = [str(t) for t in g('tasks')]
            if self.tasks == ['hover']:
                pass        # vertical take-off, hold over the start point for wave_seconds, land (no formation)
            elif not self.tasks or any(t not in ('circle', 'line') for t in self.tasks):
                raise ValueError("tasks must be ['hover'] or a list of circle/line")
            self.wave_s = float(g('wave_seconds'))
            self.max_s = float(g('max_seconds'))
            self.lead = float(g('command_delay_s'))
            # drone/mission parameters come from the YAML (swarm_v4/params.py); the old takeoff ROS params are the
            # fallback only when the YAML has no `takeoff` section
            self.params = load_params(g('params_file'))
            self.climb, self.climb_accel, self.stagger = params_takeoff(
                self.params, speed=float(g('takeoff_speed_mps')), stagger=float(g('takeoff_stagger_s')))
            self.start_area = start_area(self.params)      # (x0, x1, y0, y1); checked here so a bad file fails at start-up
            # 2026-12-04 (tag mvyaml): gates / time limits from mission.yaml `mission_timing` (defaults = the old literals)
            self.mt = params_mission_timing(self.params)
            for line in params_timing_summary(self.params):
                self.get_logger().info('effective ' + line)
            self.min_sep = float(g('min_start_sep_m'))
            self.pf_timeout = float(g('preflight_timeout_s'))
            self.pf_frames = int(g('preflight_frames'))
            self.report_dir = str(g('report_dir'))
            self.autostart = bool(g('autostart'))
            self.require_clock_sync = bool(g('require_clock_sync'))
            self.clock_sync = {}                     # latest /swarm/time_sync/status
            # planner configuration exactly as in executive.Mission.run
            pc = PlannerConfig(**mission_planner_kwargs(self.params, control_lead_s=self.lead))
            self.param_notes = check_mission(pc, self.tasks, self.params)
            for note in self.param_notes:
                self.get_logger().warn(note)
            self.get_logger().info(params_summary(self.params) + f' | hover {pc.hover_z:g} m, max speed '
                                   f'{pc.velocity_max:g} m/s, wave A={pc.wave_amplitude:g} m T={pc.wave_period_s:g} s '
                                   f'k={pc.wave_cycles:g}, rotation period {pc.rotation_period_s:.2f} s, climb '
                                   f'{self.climb:g} m/s')
            cam = CameraConfig(camera_z_m=float(g('camera_height_m')), horizontal_fov_deg=float(g('hfov_deg')),
                               marker_side_m=float(g('marker_side_m')), width=int(g('image_width')),
                               height=int(g('image_height')))
            pc.camera_wave_bounds_xy = cam.visible_bounds(pc.hover_z + pc.wave_amplitude,
                                                          buffer_m=float(g('marker_side_m'))
                                                          * self.mt['camera_view_buffer_frac'])
            self.pf_max_sigma = float(g('preflight_max_sigma_m'))
            self.planner_sigma_axes = str(g('planner_sigma_axes'))
            if self.planner_sigma_axes not in ('xyz', 'xy'):
                raise ValueError("planner_sigma_axes must be 'xyz' or 'xy'")
            self.pf_ground_tol = float(g('preflight_ground_tol_m'))
            self.pcfg = pc
            self.planner = SwarmPlanner(pc)
            # phase_offset fault: {"kind":"phase_offset","drone":"D3","degrees":90,"t0":28[,"t1":40]}
            # shifts that drone's WAVE phase by degrees/360 of a wave period (planner.phase_fault_s); + = runs ahead.
            self.phase_faults = [f for f in parse_faults(g('faults_json')) if f['kind'] == 'phase_offset']
            for f in self.phase_faults:
                if f['drone'] not in self.ids:
                    raise ValueError(f"phase_offset: unknown drone {f['drone']}")
            self.phase_fault_on = {}
            self.latency_warned = False
            self.transition_wait = None              # mission time the finished formation started settling
            self.transition_settled_since = None
            # 2026-12-01 22:5x (on request): cap 0.40 -> 0.80 s (stagger 2.0 -> 0.80; still < stagger/2, a swap is caught).
            # 2026-12-01: tolerance 0.25 -> 0.4 x stagger (0.40 s at stagger 1.0, capped at 0.40). The real drones'
            # arm-to-rise delays differ by up to ~0.4 s (slow lift-off, RC glitch), which tripped false IDENTITY_MISMATCH
            # (live_20261201_025940, 030226). Keeps stagger > 2 x tol, so a real swap (off by one stagger) is still caught.
            # 2026-12-01 (later): judge only after a real lift: rise / spurious-rise threshold 5 / 7 cm -> 15 cm, held 0.3 s,
            # ground height = median of 10 samples. A marker sitting still flickered to +0.11 m and tripped the 7 cm
            # spurious-rise test before its drone was even armed (live_20261201_034232). Measured at 15 cm the real
            # arm-to-rise delays still agree within 0.32 s (8 three-drone runs). No-rise limit 3 -> 4 s (15 cm is later).
            # 2026-12-02 (tag liftfix) on request: late_alone_ok -> a lone LATE riser is a slow lift-off, not a swap
            # (needs an early riser too). Marker 3 / 4 on 3.95-4.06 V packs rose 2.5-4.4 s late with every other drone on
            # time and landed the swarm as IDENTITY_MISMATCH (live_20261202_231252, 232151). Logged as SLOW_LIFTOFF.
            ti = self.mt['takeoff_identity']
            self.ident = P.IdentityMonitor(self.ids, tol_s=min(ti['tol_max_s'], ti['tol_frac'] * self.stagger),
                                           rise_m=ti['rise_m'], spurious_m=ti['spurious_m'], hold_s=ti['hold_s'],
                                           baseline_n=ti['baseline_n'], no_rise_after_s=ti['no_rise_s'],
                                           late_alone_ok=ti['late_alone_ok'])
            self.slow_reported = set()
            # 2026-12-01 (later, on request): no-rise limit 10 -> 15 s (loosen the take-off time limits).
            # 2026-12-01 on request: no-rise limit 4 -> 10 s. Marker 0 / marker 2 at full packs hopped 5-15 cm for 5-8 s
            # before the height integrator lifted them; at 4 s the whole swarm was landed (live_20261201_081930, 090036).
            self.pool = ThreadPoolExecutor(max_workers=1)
            self.proc_pool = None
            if bool(self.get_parameter('planner_process').value):
                import multiprocessing
                from concurrent.futures import ProcessPoolExecutor
                from swarm_v4.planner.process_job import warm_up
                self.proc_pool = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'))
                self.proc_pool.submit(warm_up)
            self.future = None
            self.future_kind = None
            self.est = EstimateCache(self.ids)
            self.sup = {}
            self.perc_ready = False
            self.perception_status = {}
            self.camera_status = {}
            self.plant_status = {}
            self.ctl_counts = Counter()
            self.tier_counts = Counter()
            self.emergency_ticks = 0
            self.planner_counts = Counter()

            self.phase = 'WAIT_SENSORS'
            self.ctl_phase = None
            self.mission_t0 = None
            self.events = [(0.0, 'WAVE_RAMP_ADJUSTED', n) for n in self.param_notes]
            self.phase_time = Counter()
            self.last_tick = None
            self.preflight_ok = 0
            self.pf_seen = {}          # drone id -> time of its latest camera detection (preflight)
            self.home = {}
            self.t_start = {}
            self.hold_t0 = None        # fix a (2026-12-01): when the current supervisor HOLD was first seen
            self.armed_sent = set()
            self.takeoff_t0 = None
            self.settle_since = None
            self.settle_t0 = None
            self.task_i = 0
            self.wave_t0 = None
            self.hover_t0 = None
            self.resume_count = 0
            self.last_release_t = -1e9
            self.ctl_seen_t = -1e9
            self.ready_since = None
            self.last_wait_log = -1e9
            self.warmup_s = float(g('startup_settle_s'))
            self.hold_refs = None
            self.last_setpoints = None
            self.outcome = 'RUNNING'
            self.stop_reason = None
            self.report_written = False
            self.wall0 = time.perf_counter()

            for d in self.ids:
                self.create_subscription(Odometry, f'/swarm/{d}/estimated_state',
                                         lambda m, d=d: self.est.on_odom(d, m, self.now()), 10)
                self.create_subscription(String, f'/swarm/{d}/estimator_health', lambda m, d=d: self.est.on_health(d, m), 10)
            self.create_subscription(String, '/swarm/perception/detections', self.on_det, 20)
            self.create_subscription(String, '/swarm/perception/status', self.on_perc_status, 10)
            self.create_subscription(String, '/camera/rgbd/status', lambda m: self._store(m, 'camera_status'), 10)
            self.create_subscription(String, '/swarm/plant_status', lambda m: self._store(m, 'plant_status'), 10)
            self.create_subscription(String, '/swarm/supervisor_status', lambda m: self._store(m, 'sup'), 10)
            self.create_subscription(String, '/swarm/control_status', self.on_ctl, 10)
            self.create_subscription(String, '/swarm/time_sync/status', lambda m: self._store(m, 'clock_sync'), 10)
            self.traj_pub = self.create_publisher(MultiDOFJointTrajectory, '/swarm/mission_trajectory', 10)
            self.status_pub = self.create_publisher(String, '/swarm/mission_status', 10)
            self.req_pub = self.create_publisher(String, '/swarm/supervisor_request', 10)
            self.arm_pub = self.create_publisher(String, '/swarm/arm_cmd', 10)
            self.create_timer(1.0 / float(g('rate_hz')), self.tick)
            self.get_logger().info(f'v4 mission executive: {self.n} drones, tasks={self.tasks}, wave {self.wave_s:.0f} s; '
                                   f'waiting for calibrated perception')

        # ------------------------------------------------------------------ plumbing
        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def rel(self, t=None):
            return 0.0 if self.mission_t0 is None else (self.now() if t is None else t) - self.mission_t0

        def headings_ready(self):
            hs = self.plant_status.get('heading')
            if not isinstance(hs, dict):            # simulation plant: heading comes straight from the plant
                return True
            return all(bool((hs.get(d) or {}).get('ready')) for d in self.ids)

        def _store(self, m, attr):
            try:
                setattr(self, attr, json.loads(m.data))
            except ValueError:
                pass

        def clock_sync_problem(self, now):
            """None if the GCS clock is synchronised with every drone (or sync is not required), else why not."""
            if not self.require_clock_sync:
                return None
            status = self.clock_sync
            if not status:
                return 'no status from clock_sync_node'
            if now - float(status.get('stamp', -1e9)) > 2.0:
                return 'clock_sync_node status is stale'
            if not status.get('synced'):
                return str(status.get('reason') or 'not synchronised')
            return None

        def event(self, kind, detail=''):
            self.events.append((round(self.rel(), 3), kind, str(detail)))
            self.get_logger().info(f'[t+{self.rel():6.2f}s] {kind} {detail}')

        def on_perc_status(self, m):
            self._store(m, 'perception_status')
            self.perc_ready = bool(self.perception_status.get('ready'))
            # The camera model allows ~55 ms capture->detection (simulated time). The python renderer costs wall time,
            # so a higher --speed turns that into MORE simulated latency; beyond ~70 ms expect PERCEPTION_GAP holds.
            lat = self.perception_status.get('capture_to_detection_ms_mean')
            if lat is not None and lat > 70.0 and not self.latency_warned:
                self.latency_warned = True
                self.get_logger().warning(
                    f'vision latency is {lat:.0f} ms of simulated time (model allows ~55 ms): the simulation is running '
                    f'faster than the python RGB-D pipeline can serve. Expect perception-gap HOLD/LAND. Lower --speed '
                    f'(0.5x or below is known to work).')

        def on_det(self, m):
            if self.phase != 'DISCOVER':
                return
            try:
                data = json.loads(m.data)
            except ValueError:
                return
            # All drones must be seen. A frame-batched source puts them in one message (n_markers == n); the D455
            # bridge publishes ONE message PER DRONE (n_markers == 1), so also accept: every drone has a detection
            # within the last 0.3 s. (Before 2026-11-29 only the first rule existed -> 2 drones could never pass.)
            now = self.now()
            for q in data.get('detections') or []:
                if isinstance(q, dict) and q.get('drone_id') in self.ids:
                    self.pf_seen[q['drone_id']] = now
            ok = data.get('n_markers', 0) == self.n or all(
                now - self.pf_seen.get(d, -math.inf) <= 0.3 for d in self.ids)
            self.preflight_ok = self.preflight_ok + 1 if ok else 0

        def on_ctl(self, m):
            try:
                x = json.loads(m.data)
            except ValueError:
                return
            self.ctl_seen_t = self.now()
            if x.get('mission') not in ('TAKEOFF', 'SETTLE', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND'):
                return
            self.ctl_counts[x.get('status')] += 1
            dg = x.get('diagnostics') or {}
            if x.get('status') == 'SAFE_CANDIDATE':
                self.tier_counts[f"{x.get('mission')}:tier{dg.get('tier', 0)}"] += 1
                if dg.get('emergency'):
                    self.emergency_ticks += 1

        def request(self, cmd, reason, drones=None):
            self.req_pub.publish(json_msg({'cmd': cmd, 'reason': reason, 'drones': drones}))
            if cmd == 'release':
                self.last_release_t = self.now()
                self.sup['swarm_mode'] = 'CONTINUE'     # optimistic until the supervisor's next status
                self.sup['resume_ok'] = False

        def land(self, reason):
            self.request('land', reason)
            self.set_phase('LAND')

        def arm(self, d):
            self.arm_pub.publish(json_msg({'drones': {d: True}, 'source': 'executive'}))
            self.armed_sent.add(d)

        def set_phase(self, p):
            if p != self.phase:
                self.phase = p

        @property
        def swarm_mode(self):
            return self.sup.get('swarm_mode', 'CONTINUE')

        def feed_planner(self, fused):
            for d in self.ids:
                s = fused[d]
                sig = s.pos_sigma[:2] if self.planner_sigma_axes == 'xy' else s.pos_sigma
                self.planner.update(DroneState(d, s.position, s.velocity, s.raw.control_time,
                                               float(max(sig)), s.status))

        def submit(self, kind, fn, *a):
            self.future = self.pool.submit(fn, *a)
            self.future_kind = kind

        def submit_planner(self, kind, steps):
            """Planner steps [(method, args, kwargs)]: in the child process when planner_process, else in the thread."""
            if self.proc_pool is not None:
                from swarm_v4.planner.process_job import run_planner_steps, PlannerFuture
                self.future = PlannerFuture(self.proc_pool.submit(run_planner_steps, self.planner, steps), self)
                self.future_kind = kind
            else:
                def job():
                    res = None
                    for name, args, kwargs in steps:
                        res = getattr(self.planner, name)(*args, **kwargs)
                    return res
                self.submit(kind, job)

        def publish_refs(self, refs, stamp, ctl_phase):
            self.traj_pub.publish(make_traj_msg(self.ids, refs, stamp))
            self.ctl_phase = ctl_phase

        def hold_at(self, positions):
            z = np.zeros(3)
            return {d: (np.asarray(positions[d], float), z, z) for d in self.ids}

        # ------------------------------------------------------------------ worker jobs (planner owned by worker)
        def _job_plan(self, task, now, ids):
            self.planner.request(task, ids=ids)
            return self.planner.plan_now(now)

        # ------------------------------------------------------------------ tick
        def tick(self):
            now = self.now()
            if self.last_tick is not None and self.mission_t0 is not None:
                self.phase_time[self.phase] += now - self.last_tick
            self.last_tick = now
            self.ctl_phase = None
            if self.phase == 'DONE':
                self.status(now)
                return
            if self.phase == 'WAIT_SENSORS':
                # The standalone executive owns every component; here they are separate processes, so the
                # discovery window (3 s, as in v4) only opens once the WHOLE loop is live and has settled.
                cs = self.camera_status
                cam_frames = cs.get('frames') or 0
                captured = cam_frames + sum(cs.get(k) or 0 for k in ('hidden', 'blackout', 'dropped'))
                ready = {
                    'camera_capturing': captured > 20,      # hide_camera (anti-leak) captures but publishes nothing
                    'perception': self.perc_ready and ((self.perception_status.get('frames') or 0) > 20 or cam_frames == 0),
                    'supervisor': now - float(self.sup.get('stamp', -1e9)) < 0.3,
                    'controller': now - self.ctl_seen_t < 0.3,
                    'clock_sync': self.clock_sync_problem(now) is None,
                    # hardware bridge only (the simulated plant reports no 'heading'): the controller needs every
                    # drone's heading, which the bridge publishes once its compass offset is learnt from marker yaw.
                    # Arming before that ends in MISSING_STATE_OR_HEADING (seen with the D455f tracker, whose yaw
                    # stays ambiguous for its first ~10 s).
                    'heading': self.headings_ready()}
                # hardware bridge only: every drone's accelerometer re-levelled on the floor before anything arms
                acc_ok, acc_failed, acc_wait = acc_calibration_check(self.plant_status, self.ids)
                ready['acc_calibration'] = acc_ok
                if acc_failed:
                    self.finish('PREFLIGHT_REJECTED', f'ACC_CALIBRATION_FAILED {acc_failed}')
                    self.status(now)
                    return
                if all(ready.values()):
                    self.ready_since = self.ready_since if self.ready_since is not None else now
                else:
                    self.ready_since = None
                    if now - self.last_wait_log > 5.0:
                        self.last_wait_log = now
                        self.get_logger().info('waiting for: ' + ', '.join(k for k, v in ready.items() if not v) +
                                               (f' [{acc_wait}]' if not acc_ok else ''))
                if self.autostart and self.ready_since is not None and now - self.ready_since >= self.warmup_s:
                    self.mission_t0 = now
                    self.set_phase('DISCOVER')
                    self.event('MISSION_START', 'camera, perception, GCS, supervisor and controller live; '
                                                'preflight discovery window opened')
                    ac = self.plant_status.get('acc_calibration')
                    if isinstance(ac, dict):
                        self.event('ACC_CALIBRATION', ', '.join(
                            f"{d}:{(ac.get(d) or {}).get('state')} before={(ac.get(d) or {}).get('before_deg')} "
                            f"after={(ac.get(d) or {}).get('after_deg')}" for d in self.ids))
                    if self.require_clock_sync:
                        self.event('CLOCK_SYNC_OK', ', '.join(
                            f"{d}:offset={s.get('offset_ms')}ms,delay={s.get('link_delay_ms')}ms"
                            for d, s in sorted((self.clock_sync.get('drones') or {}).items())))
                self.status(now)
                return
            fused = self.est.all()
            rel = self.rel(now)
            if fused is None:
                if self.phase == 'DISCOVER' and rel > self.pf_timeout:
                    self.finish('PREFLIGHT_REJECTED', f'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_{self.pf_timeout:.0f}S')
                self.status(now)
                return
            if self.phase != 'DISCOVER':
                for d in self.ids:
                    self.ident.observe(d, now, float(fused[d].position[2]))
            if rel > self.max_s and self.phase not in ('LAND', 'DONE'):
                self.stop_reason = 'MAX_SECONDS_REACHED'
                self.event('MISSION_TIME_LIMIT', f'{self.max_s:.0f} s')
                self.land('MISSION_TIME_LIMIT')
            sm = self.swarm_mode
            if sm == 'HOLD':
                if self.hold_t0 is None:
                    self.hold_t0 = now
            else:
                self.hold_t0 = None
            if sm == 'LAND' and self.phase not in ('LAND',):
                self.set_phase('LAND')
            t_exec = now + self.lead
            self.apply_phase_faults(rel)

            # ===== phase machine (executive.Mission.run) =========================================
            if self.phase == 'DISCOVER':
                self.discover(now, rel, fused)
            if self.phase in ('TAKEOFF', 'SETTLE'):
                self.takeoff_settle(now, rel, fused, t_exec)
            if self.phase == 'PLAN':
                self.plan_phase(now, fused, t_exec)
            if self.phase == 'HOVER' and sm == 'CONTINUE':
                self.hover_phase(now, t_exec)
            if self.phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION') and sm == 'CONTINUE':
                self.mission_phase(now, rel, fused)
            # resume after a cleared supervisor HOLD (the supervisor is another node: wait for its status to show
            # the release before another resume can be considered)
            if (self.sup.get('resume_ok') and sm == 'HOLD' and self.future is None
                    and now - self.last_release_t > 0.5 and self.sup.get('stamp', 0) > self.last_release_t):
                self.resume(now, fused)
            # mission end: everyone landed and disarmed
            dm = self.sup.get('drone_mode', {})
            if self.phase == 'LAND' and dm and all(dm.get(d) == 'DISARMED' for d in self.ids):
                fault_land = any(f[3] in ('LAND', 'DISARM') and not str(f[4]).startswith('MISSION_COMPLETE')
                                 for f in self.sup.get('faults', []))
                self.finish('TIMEOUT' if self.stop_reason == 'MAX_SECONDS_REACHED' else
                            ('FAULT_LANDING_COMPLETED' if fault_land else 'COMPLETED'), self.stop_reason)
            self.status(now)

        # Fault injection: switch the planner's per-drone wave phase shift on/off on mission time (rel = s since MISSION_START).
        def apply_phase_faults(self, rel):
            if not self.phase_faults:
                return
            shifts = {}
            for i, f in enumerate(self.phase_faults):
                active = f['t0'] <= rel and ('t1' not in f or rel < f['t1'])
                seconds = float(f['degrees']) / 360.0 * self.pcfg.wave_period_s
                if active:
                    shifts[f['drone']] = shifts.get(f['drone'], 0.0) + seconds
                if active != self.phase_fault_on.get(i, False):
                    self.phase_fault_on[i] = active
                    self.event('PHASE_FAULT_ON' if active else 'PHASE_FAULT_OFF',
                               f"{f['drone']} {f['degrees']:+g} deg = {seconds:+.3f} s of a {self.pcfg.wave_period_s:g} s wave")
            self.planner.phase_fault_s = shifts

        # Runs preflight ground checks (marker stability, initial separation, geofence, altitude).
        def discover(self, now, rel, fused):
            if rel > self.pf_timeout and self.preflight_ok < self.pf_frames:
                self.finish('PREFLIGHT_REJECTED', f'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_{self.pf_timeout:.0f}S')
                return
            if self.preflight_ok >= self.pf_frames and all(max(fused[d].pos_sigma) < self.pf_max_sigma and
                                                           fused[d].status in ('TRACKING', 'PREDICTED') for d in self.ids):
                pc = self.pcfg
                obs = {d: fused[d].position.copy() for d in self.ids}
                mind = min_pairwise_distance([obs[d][:2] for d in self.ids], default=math.inf)   # inf for one drone
                x0, x1, y0, y1 = self.start_area
                within = all(x0 < p[0] < x1 and y0 < p[1] < y1 for p in obs.values())
                grounded = all(abs(p[2]) < self.pf_ground_tol for p in obs.values())
                why = None
                if mind < self.min_sep - 0.05:
                    why = f'PREFLIGHT_START_SPACING {mind:.3f}'
                elif not within:
                    why = f'PREFLIGHT_GROUND_GEOFENCE start x {x0:+.2f}..{x1:+.2f} y {y0:+.2f}..{y1:+.2f}'
                elif not grounded:
                    why = 'PREFLIGHT_NOT_ON_GROUND'
                elif self.tasks[0] != 'hover':
                    try:
                        choose_formation(np.array([[*obs[d][:2], pc.hover_z] for d in self.ids]), self.tasks[0], pc)
                    except ValueError as ex:
                        why = 'PREFLIGHT_FORMATION_FOV ' + str(ex)
                if why is None and self.clock_sync_problem(now) is not None:
                    # never arm on unsynchronised clocks: every age / staleness gate depends on them
                    why = 'PREFLIGHT_CLOCK_SYNC ' + self.clock_sync_problem(now)
                if why:
                    self.finish('PREFLIGHT_REJECTED', why)
                    return
                self.home = {d: obs[d][:2].copy() for d in self.ids}
                self.takeoff_t0 = now
                for i, d in enumerate(self.ids):
                    self.t_start[d] = now + i * self.stagger
                self.set_phase('TAKEOFF')
                self.event('ARM_AFTER_PREFLIGHT', f'min_ground_sep={mind:.3f} homes=' +
                           ','.join(f'{d}:({p[0]:.2f},{p[1]:.2f})' for d, p in self.home.items()))

        # Coordinates staggered drone arming, vertical climb, and hover settling with identity verification.
        def takeoff_settle(self, now, rel, fused, t_exec):
            disarmed = set(self.sup.get('disarmed', []))
            for d in self.ids:
                if now >= self.t_start[d] - 1e-9 and d not in self.armed_sent and d not in disarmed:
                    self.arm(d)
                    self.ident.commanded(d, now)
            bad = self.ident.evaluate(now)
            hz = self.pcfg.hover_z
            new_slow = sorted(set(getattr(self.ident, 'slow', ())) - self.slow_reported)
            if new_slow:
                self.slow_reported.update(new_slow)
                self.event('SLOW_LIFTOFF', f'{new_slow} rose late with no early riser: slow lift-off, not a marker swap')
            if bad:
                self.event('IDENTITY_MISMATCH', bad)
                self.land(f'IDENTITY_MISMATCH {bad}')
                return
            # executive.py measures this from mission start, where DISCOVER takes ~0.3 s; here discovery has real
            # sensor start-up time, so measure from the takeoff command instead.
            # 2026-11-29: the ramp reaches hz only ~7.4 s after the take-off command (0.15 m/s), so the old 10 s + stagger
            # limit left ~3 s at 1 m. Count 8 s after the slowest ramp has finished instead.
            ramp_s = profile_time_at(hz - 1e-4, hz, self.climb, self.climb_accel)   # full ramp length (~7.4 s)
            # 2026-12-01 on request: slack after the slowest ramp 8 -> 12 s (no-rise limit is now 10 s; a late riser
            # still needs ~4 s to climb). 2 drones: 15.2 -> 19.2 s; 4 drones: 17.2 -> 21.2 s.
            # 2026-12-01 (later, on request): + 6 s per drone (3 drones never were inside +-0.10 m together within 20 s,
            # live_20261201_124158). 1 drone 18.2 -> 24.2 s, 2: 19.2 -> 31.2 s, 3: 20.2 -> 38.2 s, 4: 21.2 -> 45.2 s.
            tt = self.mt['takeoff_timeout']
            if self.phase == 'TAKEOFF' and now - self.takeoff_t0 > max(
                    tt['base_s'] + self.stagger * self.n,
                    ramp_s + self.stagger * self.n + tt['extra_s'] + tt['per_drone_s'] * self.n):
                self.land('TAKEOFF_TIMEOUT')
                return
            # 2026-11-29: a Pluto leaves the floor much faster than the 0.15 m/s ramp (0.8 m after 3 s while the ramp was
            # at 0.4 m). The controller then pushed it DOWN for ~5 s, the height integrator wound negative and the drone
            # hung at ~0.8 m for 10 s (live_20261129_160822 D1, 042942 hover sag; two drones never inside +-0.10 m of 1 m
            # together -> TAKEOFF_TIMEOUT). While climbing, move each ramp forward to the drone's own height (never back,
            # never past hz): the reference no longer pulls a drone down that is still below the hover height.
            if self.phase == 'TAKEOFF':
                for d in self.ids:
                    if d not in self.armed_sent or now < self.t_start[d]:
                        continue
                    zd = float(fused[d].position[2])
                    vzd = float(fused[d].velocity[2])
                    zr = takeoff_profile(now - self.t_start[d], hz, self.climb, self.climb_accel)[0]
                    # F3 (2026-11-29): never while the drone is still shooting up (vz above the climb speed + 0.10).
                    # Re-basing a leaping drone put the reference ON it with the cruise climb velocity, which removed
                    # the position error that brakes it: 0.76 m/s at 0.63 m -> 1.2-1.3 m overshoot (193820, 192208).
                    # It is re-based once it has slowed down, so a drone still below 1 m is not pulled back down.
                    if 0.10 < zd < hz - 0.02 and zd > zr + 0.03 and vzd <= self.climb + 0.10:
                        self.t_start[d] = min(self.t_start[d], now - profile_time_at(zd, hz, self.climb, self.climb_accel))
            # 2026-12-02 (tag altband) on request: band 0.10 -> 0.15 m (all drones inside together: 230940 took 23.8 s with
            # D3 inside only 3 %; replay: +-0.15 reached at 11.5 s). SETTLE -> PLAN gate (0.13 m / 0.14 m/s) unchanged.
            if self.phase == 'TAKEOFF' and all(abs(fused[d].position[2] - hz) < self.mt['takeoff_altitude_band_m']
                                               for d in self.ids):
                self.set_phase('SETTLE')
                self.settle_since = None
                self.settle_t0 = now
                self.event('ALTITUDE_REACHED')
            if self.phase == 'SETTLE':
                sg = self.mt['settle']
                stable = all(np.linalg.norm(fused[d].velocity) < sg['speed_m_s'] and
                             np.linalg.norm(fused[d].position - np.array([*self.home[d], hz])) < sg['tol_m']
                             for d in self.ids)
                if stable:
                    self.settle_since = self.settle_since if self.settle_since is not None else now
                    if now - self.settle_since > sg['dwell_s']:
                        self.set_phase('PLAN')
                else:
                    self.settle_since = None
                # 2026-12-01 on request: was 25 s after the take-off command, so a long take-off left SETTLE almost no time.
                # Now also at least 15 s + 3 s per drone after ALTITUDE_REACHED.
                st = self.mt['settle_timeout']
                if now - self.takeoff_t0 > st['min_since_takeoff_s'] and (
                        self.settle_t0 is None or now - self.settle_t0 > st['base_s'] + st['per_drone_s'] * self.n):
                    self.land('SETTLE_TIMEOUT')
                    return
            if self.phase in ('TAKEOFF', 'SETTLE'):
                refs = {}
                for d in self.ids:
                    z, vz, az = takeoff_profile(max(0.0, now - self.t_start[d]), hz, self.climb, self.climb_accel)
                    refs[d] = (np.array([*self.home[d], z]), np.array([0, 0, vz]), np.array([0, 0, az]))
                self.publish_refs(refs, t_exec, self.phase)

        # Dispatches Hungarian slot matching and transition planning to worker thread while maintaining hover.
        def plan_phase(self, now, fused, t_exec):
            hz = self.pcfg.hover_z
            if self.tasks[self.task_i] == 'hover':
                self.hover_t0 = now
                self.set_phase('HOVER')
                self.event('HOVER_STARTED', f'holding ({", ".join(f"{d}:{p[0]:.2f},{p[1]:.2f}" for d, p in self.home.items())})'
                                            f' at {hz:g} m for {self.wave_s:g} s')
                self.hover_phase(now, t_exec)
                return
            if self.future is None:
                self.feed_planner(fused)
                self.submit_planner('plan', [('request', (self.tasks[self.task_i],), {'ids': list(self.ids)}),
                                             ('plan_now', (now,), {})])
                self.event('PLANNING_STARTED', self.tasks[self.task_i])
            if self.future_kind == 'plan' and self.future.done():
                fut, self.future, self.future_kind = self.future, None, None
                try:
                    res = fut.result()
                except Exception as ex:  # noqa: BLE001
                    self.land(f'PLAN_EXCEPTION {ex}')
                    return
                if res.status != 'ACQUIRE':
                    self.land('PLAN_FAILED ' + str(res.info))
                    return
                self.event('HUNGARIAN_PLAN_ACCEPTED', f'{self.tasks[self.task_i]} {res.info}')
                self.set_phase('ACQUIRE')
                return
            # hover over home at hover_z while the worker plans (SETTLE semantics for the controller)
            self.publish_refs(self.hold_at({d: [*self.home[d], hz] for d in self.ids}), t_exec, 'SETTLE')

        # task 'hover': hold the take-off point (x, y of home) at hover height, then a normal landing.
        def hover_phase(self, now, t_exec):
            hz = self.pcfg.hover_z
            self.publish_refs(self.hold_at({d: [*self.home[d], hz] for d in self.ids}), t_exec, 'SETTLE')
            if now - self.hover_t0 >= self.wave_s:
                self.event('LANDING_STARTED')
                self.land('MISSION_COMPLETE_LANDING')

        # Steps planner through active mission phases (ACQUIRE, WAVE, TRANSITION, COMPLETE) and handles recovery.
        def mission_phase(self, now, rel, fused):
            t_exec = now + self.lead
            if self.future is not None:
                if not self.future.done():
                    if self.hold_refs is not None:
                        self.publish_refs(self.hold_refs[0], t_exec, self.hold_refs[1])
                    return
                fut, kind = self.future, self.future_kind
                self.future, self.future_kind = None, None
                try:
                    res = fut.result()
                except Exception as ex:  # noqa: BLE001
                    self.land(f'{kind.upper()}_EXCEPTION {ex}')
                    return
                if kind == 'transition':
                    if res.status != 'ACQUIRE':
                        self.land('TRANSITION_PLAN_FAILED ' + str(res.info))
                        return
                    self.set_phase('ACQUIRE')
                elif kind == 'recovery_replan':
                    if res.status == 'ACQUIRE':
                        self.event('LOCAL_RECOVERY_REPLAN_SAME_SLOTS')
                    else:
                        self.request('hold', f'PLANNER {res.status}: {res.info.get("reason")}')
                        self.event('PLANNER_FAULT_HOLD', res.info.get('reason'))
                        return
                self.hold_refs = None
            if self.transition_wait is not None:
                self.wait_for_transition(now, fused, t_exec)
                return
            self.feed_planner(fused)
            prev_status = self.planner.status
            out = self.planner.step(now)
            self.planner_counts[out.status] += 1
            if out.status == 'RECOVERY' and prev_status != 'RECOVERY':
                trk = {d: round(float(np.linalg.norm(fused[d].position - out.setpoints[d].position)), 3)
                       for d in self.ids if d in out.setpoints} if out.setpoints else {}
                self.event('PLANNER_RECOVERY', f'est-vs-ref={trk} info=' +
                           json.dumps({k: v for k, v in out.info.items() if k in ('risks', 'warnings', 'reason', 'brake',
                                       'safety_mode', 'pairs', 'trigger')}, default=str)[:500])
            if out.status == 'RECOVERY' and out.info.get('replan_ready'):
                pos = {d: (self.last_setpoints[d].position if self.last_setpoints and d in self.last_setpoints
                           else fused[d].position) for d in self.ids}
                if getattr(self.pcfg, 'recovery_hold_z', False):
                    # 2026-12-01: hold during the re-plan at the hover height, not at the (possibly sagged) height
                    pos = {d: np.array([p[0], p[1], self.pcfg.hover_z], float) for d, p in pos.items()}
                self.hold_refs = (self.hold_at(pos), 'RECOVERY')
                self.submit_planner('recovery_replan', [('replan_after_recovery', (now,), {})])
                self.publish_refs(self.hold_refs[0], t_exec, 'RECOVERY')
                return
            if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
                self.request('hold', f'PLANNER {out.status}: {out.info.get("reason")}')
                self.event('PLANNER_FAULT_HOLD', out.info.get('reason'))
                return
            if not out.setpoints:
                return
            refs = {d: (r.position, r.velocity, r.acceleration) for d, r in out.setpoints.items()}
            stamp = next(iter(out.setpoints.values())).stamp
            self.set_phase(out.status)
            self.last_setpoints = out.setpoints
            if self.phase == 'WAVE' and self.wave_t0 is None:
                self.wave_t0 = now
                self.event('WAVE_STARTED', self.tasks[self.task_i])
            if self.phase == 'WAVE' and now - self.wave_t0 >= self.wave_s and self.planner.stop_tau is None:
                self.planner.stop()
                self.event('WAVE_STOP_REQUESTED')
            self.publish_refs(refs, stamp, out.status)
            if self.phase == 'COMPLETE':
                self.task_i += 1
                self.wave_t0 = None
                if self.task_i < len(self.tasks):
                    self.event('FORMATION_TRANSITION', self.tasks[self.task_i])
                    self.hold_refs = (refs, 'COMPLETE')
                    self.set_phase('TRANSITION')
                    # The planner refuses to plan while any drone moves faster than max_start_speed_m_s, and right
                    # after the wave stops the drones are still coasting (0.18-0.20 m/s was measured with 3 drones).
                    # Hold the final formation until everyone has settled, THEN plan (see wait_for_transition).
                    self.transition_wait = now
                    self.transition_settled_since = None
                else:
                    self.event('LANDING_STARTED')
                    self.land('MISSION_COMPLETE_LANDING')

        # Holds the finished formation until every drone is slow enough for the planner, then plans the next formation.
        def wait_for_transition(self, now, fused, t_exec):
            self.publish_refs(self.hold_refs[0], t_exec, self.hold_refs[1])
            limit = 0.7 * self.pcfg.max_start_speed_m_s           # margin below the planner's own limit
            speeds = {d: float(np.linalg.norm(fused[d].velocity)) for d in self.planner.ids}
            settled = all(v < limit for v in speeds.values())
            if settled:
                if self.transition_settled_since is None:
                    self.transition_settled_since = now
            else:
                self.transition_settled_since = None
            waited = now - self.transition_wait
            tr = self.mt['transition']
            if self.transition_settled_since is not None and now - self.transition_settled_since >= tr['dwell_s']:
                self.event('TRANSITION_PLANNING', f'all drones below {limit:.2f} m/s after {waited:.1f} s')
            elif waited > tr['settle_timeout_s']:
                worst = max(speeds, key=speeds.get)
                self.event('TRANSITION_SETTLE_TIMEOUT', f'{worst} still at {speeds[worst]:.2f} m/s after '
                                                        f'{tr["settle_timeout_s"]:g} s; planning anyway')
            else:
                return
            self.transition_wait = None
            self.transition_settled_since = None
            self.feed_planner(fused)
            self.submit_planner('transition', [('request', (self.tasks[self.task_i],), {'ids': list(self.planner.ids)}),
                                               ('plan_now', (now,), {})])

        # Resumes trajectory execution after supervisor reports fault condition cleared for required dwell time.
        def resume(self, now, fused):
            """executive.py: resume after the supervisor reports the HOLD cause cleared for 1 s."""
            dm = self.sup.get('drone_mode', {})
            disarmed = set(self.sup.get('disarmed', []))
            self.transition_wait = None              # a resume replans from scratch
            self.transition_settled_since = None
            if self.phase in ('TAKEOFF', 'SETTLE'):
                self.resume_count += 1
                if self.resume_count > 3:
                    self.land('TOO_MANY_RESUMES')
                    return
                hz = self.pcfg.hover_z
                # fix a (2026-12-01): resume each ramp at max(current height, ramp height when the hold began); was the
                # current height only (a drone on the floor restarted its ramp from the bottom)
                for d in self.ids:
                    self.t_start[d] = resume_ramp_start(now, self.hold_t0, self.t_start[d], fused[d].position[2], hz,
                                                        self.climb, self.climb_accel)
                self.hold_t0 = None
                self.request('release', 'RESUMED_TAKEOFF_AFTER_HOLD')
                self.event('RESUMED_TAKEOFF_AFTER_HOLD')
            elif self.phase == 'HOVER' or (self.phase == 'PLAN' and self.tasks[0] == 'hover'):
                self.resume_count += 1
                if self.resume_count > 3:
                    self.land('TOO_MANY_RESUMES')
                    return
                self.request('release', 'RESUMED_HOVER_AFTER_HOLD')
                self.event('RESUMED_HOVER_AFTER_HOLD')
            elif self.phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'TRANSITION', 'PLAN'):
                self.resume_count += 1
                if self.resume_count > 3:
                    self.land('TOO_MANY_RESUMES')
                    return
                survivors = [d for d in self.ids if d not in disarmed and dm.get(d) != 'LAND']
                self.feed_planner(fused)
                self.submit('resume', self.planner.resume_after_hold, now, survivors)
                res = self.future.result()        # executive.py resumes synchronously; supervisor HOLD covers the stall
                self.future, self.future_kind = None, None
                if res.status == 'ACQUIRE':
                    self.request('release', f'RESUMED_AFTER_HOLD survivors={survivors}')
                    self.set_phase('ACQUIRE')
                    self.wave_t0 = None
                    self.event('RESUMED_AFTER_HOLD', f'survivors={survivors}')
                else:
                    self.land('RESUME_FAILED ' + str(res.info))

        # ------------------------------------------------------------------ status / report
        def status(self, now):
            self.status_pub.publish(json_msg({
                'phase': self.phase, 'controller_phase': self.ctl_phase, 'mission_t0': self.mission_t0,
                'stamp': now, 't_rel': round(self.rel(now), 3), 'task': self.tasks[min(self.task_i, len(self.tasks) - 1)],
                'tasks': self.tasks, 'task_index': self.task_i, 'planner_status': self.planner.status,
                'planning_in_progress': self.future is not None, 'swarm_mode': self.swarm_mode,
                'outcome': self.outcome, 'stop_reason': self.stop_reason, 'events': self.events[-12:]}))

        # Concludes mission execution, transitions phase to DONE, and triggers mission report writing.
        def finish(self, outcome, reason):
            if self.phase == 'DONE':
                return
            self.outcome = outcome
            self.stop_reason = reason
            self.set_phase('DONE')
            self.event('MISSION_END', f'{outcome} {reason or ""}')
            self.write_report()
            if self.exit_after_done_s >= 0 and self.exit_timer is None:
                # wall-clock timer: the simulated /clock may stop once the mission is over
                from rclpy.clock import Clock, ClockType
                self.get_logger().info(f'mission over: executive exits in {self.exit_after_done_s:g} s '
                                       f'(simulation shuts down; exit_on_end:=false keeps it open)')
                self.exit_timer = self.create_timer(self.exit_after_done_s, self._exit_now,
                                                    clock=Clock(clock_type=ClockType.STEADY_TIME))

        def _exit_now(self):
            raise SystemExit(0)

        # Serializes comprehensive mission events, timing, supervisor statistics, and flight metrics to JSON.
        def write_report(self):
            if self.report_written:
                return
            self.report_written = True
            rep = dict(
                config=dict(n=self.n, tasks=self.tasks, wave_s=self.wave_s, max_seconds=self.max_s),
                outcome=self.outcome, stop_reason=self.stop_reason, mission_seconds=round(self.rel(), 2),
                events=self.events, faults_logged=self.sup.get('faults', []),
                supervisor_stats=self.sup.get('stats'), supervisor_final_modes=self.sup.get('drone_mode'),
                controller_status_counts=dict(self.ctl_counts), controller_tier_counts_by_phase=dict(self.tier_counts),
                controller_emergency_ticks=self.emergency_ticks, planner_status_counts=dict(self.planner_counts),
                phase_seconds={a: round(b, 2) for a, b in self.phase_time.items()},
                perception=self.perception_status, camera=self.camera_status,
                clock_sync=dict(required=self.require_clock_sync, synced=self.clock_sync.get('synced'),
                                drones=self.clock_sync.get('drones')),
                plant=dict(hard_landings=self.plant_status.get('hard_landings'),
                           touchdown_impact_speeds_m_s=self.plant_status.get('touchdown_impact_speeds_m_s'),
                           rc_packets_sent=self.plant_status.get('rc_packets_sent'),
                           rc_packets_lost=self.plant_status.get('rc_packets_lost'),
                           faults_injected=self.plant_status.get('faults_injected')),
                truth_forwarded_to_estimator=False,
                notes=['Truth-based metrics (min separation, tracking/estimation error) are in the logger run folder '
                       '(summary.txt / timeseries.csv) and /swarm/metrics, computed from ground truth outside the GCS.',
                       'Yaw is not estimated from vision; the IMU heading is used.',
                       'Firmware RC-loss failsafe in the plant is an ASSUMPTION; Pluto behaviour is UNVERIFIED.'])
            d = self.report_dir or os.path.expanduser('~/swarm_sim_logs')
            try:
                os.makedirs(d, exist_ok=True)
                path = os.path.join(d, f'mission_v4_n{self.n}_report.json')
                with open(path, 'w') as fh:
                    json.dump(rep, fh, indent=2, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
                self.get_logger().info(f'MISSION {self.outcome}: report written to {path}')
            except OSError as e:
                self.get_logger().error(f'could not write report: {e}')

    node = V4ExecutiveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.phase not in ('DONE',) and node.mission_t0 is not None:
            node.outcome = node.outcome if node.outcome != 'RUNNING' else 'ENDED'
            node.stop_reason = node.stop_reason or 'SHUTDOWN'
            node.write_report()
        node.pool.shutdown(wait=False, cancel_futures=True)
        if node.proc_pool is not None:
            node.proc_pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
