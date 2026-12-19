#!/usr/bin/env python3
"""v4 truth plant: one `swarm_v4.simulation.rigid_body.RigidBodyQuad` per drone, starting DISARMED ON THE GROUND.

Ported from swarm_v4.mission/executive.py (class World + baro model + plant-side fault hooks):
  * 6-DoF rigid body, angle-mode stand-in flight controller, 4 motors with first-order lag
  * RC uplink LinkModel: delay / jitter / loss / blackout windows, hold-last-value
  * PlantMismatch: mass, per-motor thrust, motor tau, drag, hover-RC bias, RC scales, wind + OU gust, inertia
  * assumed firmware RC-loss failsafe (level + gentle descent) -- UNVERIFIED on Pluto
  * touchdown impact tracking (hard landing flag)
  * barometer SENSOR MODEL: 20 Hz, 0.10 s lag, random-walk bias, white noise, optional baro_jump fault

Inputs : /swarm/rc_candidates (JSON from the controller), /swarm/arm_cmd (JSON), /swarm/mission_status (mission_t0)
Outputs: /swarm/<id>/ground_truth (+_rpy)  -> camera renderer + metrics/logger ONLY (truth boundary)
         /swarm/<id>/baro_sample, /swarm/<id>/imu_heading, /swarm/<id>/telemetry (attitude/armed/link) -> GCS
         /swarm/plant_status
Fault times (faults_json) are seconds after mission start (the executive's DISCOVER start), as in v4.
SIMULATION ONLY. Every QuadParameters value is PROVISIONAL (see rigid_body.PROVISIONAL_PARAMETER_NOTE).
"""
import json
import math
import time
from collections import deque
from dataclasses import asdict

import numpy as np

from swarm_v4.simulation.rigid_body import (RigidBodyQuad, QuadParameters, LinkModel, PlantMismatch,
                                         PROVISIONAL_PARAMETER_NOTE)
from swarm_v4.simulation.realism import Realism, load_realism, physics_overrides
from swarm_v4.swarm_size import check_drone_count
from swarm_v4.sim_pacing import VisionPacer
from .ros_helpers import to_stamp
from .clock_sync_node import PROBE_TOPIC, reply_topic
from swarm_v4.params import load_params, spawn_bounds
from .v4_common import euler_to_quat, parse_faults, parse_starts, start_layout, json_msg, read_traj_msg

PLANT_FAULTS = ('rc_blackout', 'motor_degrade', 'wind', 'tilt_kick', 'baro_jump')


class _ViewerAdapter:
    """Lets the existing pluto_viewer (PyBullet / Gazebo, render-only) draw the v4 bodies."""

    def __init__(self, n):
        self.sdf = {'com_offset': np.zeros(3)}
        self.s = np.array([1.0, -1.0, 1.0, -1.0])
        self.p = np.zeros((n, 3))
        self.q = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))
        self.om = np.zeros((n, 4))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Vector3Stamped, PoseArray, Pose
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from rosgraph_msgs.msg import Clock
    from trajectory_msgs.msg import MultiDOFJointTrajectory
    from std_msgs.msg import Header

    rclpy.init(args=args)

    class V4PlantNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_plant')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('seed', 1), ('starts_json', ''),
                         ('params_file', ''),   # only for the start area of the random ground layout
                         # physics runs at 1/physics_dt (100 Hz); published rates are kept moderate because every
                         # rclpy subscriber pays ~1 ms executor overhead per message
                         ('physics_dt', 0.01), ('truth_hz', 50.0), ('baro_hz', 20.0), ('heading_hz', 50.0),
                         ('telemetry_hz', 20.0),
                         ('link_delay_s', 0.03), ('link_jitter_s', 0.01), ('link_loss_prob', 0.0),
                         ('firmware_failsafe_s', 0.6),
                         ('baro_sigma_m', 0.02), ('baro_bias_rw_m_sqrt_s', 0.004), ('baro_lag_s', 0.10),
                         ('baro_bias_init_sd_m', 0.04), ('baro_report_sigma_m', 0.04),
                         ('mass_scale', 1.0), ('thrust_scale', [1.0, 1.0, 1.0, 1.0]), ('motor_tau_scale', 1.0),
                         ('drag_scale', 1.0), ('hover_rc_bias', 0.0), ('rc_per_mps2_scale', 1.0),
                         ('rc_per_rad_scale', 1.0), ('wind_x', 0.0), ('wind_y', 0.0), ('gust_sd_mps', 0.0),
                         ('inertia_scale', 1.0), ('faults_json', ''), ('viewer', 'none'),
                         # PyBullet window overlays: desired + actual trails and the target ball per drone
                         ('show_paths', True), ('trail_len', 150),
                         # VisionPacer (sim_pacing.py): never let simulated time outrun the python vision pipeline by
                         # more than camera_latency_s + vision_max_lag_s, so any requested speed stays valid
                         ('vision_pacing', True), ('vision_max_lag_s', 0.04), ('camera_latency_s', 0.0),
                         ('publish_clock', True), ('max_catchup_steps', 3),
                         # simulated seconds per wall second. <1 gives the Python RGB-D/perception pipeline time
                         # so that its compute delay (in SIMULATED time) stays within the modelled sensor latency
                         ('real_time_factor', 1.0),
                         # executive.py feeds the controller a constant heading of 0 (yaw not estimated); True
                         # reproduces that, False publishes the plant's true yaw as an IMU heading
                         ('heading_zero', False),
                         # each drone's own clock = simulated time + its offset (seconds, drone_ids order; a
                         # single value applies to every drone). Its sensor stamps and its clock-sync replies
                         # use that clock, so a non-zero value exercises the GCS clock synchronisation.
                         ('drone_clock_offset_s', [0.0]),
                         # only drawn by the Gazebo window (overhead camera above the world origin)
                         ('camera_height_m', 5.01), ('hfov_deg', 100.0),
                         # image height / width = world y / world x of the drawn view (fov87: 58 x 87 deg -> 1.711)
                         ('camera_aspect', 0.75),
                         # real-drone effects (simulation/realism.py, config/sim_realism.yaml); '' = the default file
                         ('realism', False), ('realism_file', ''),
                         # 'plant' = this node integrates the drones (default); 'gazebo' = Gazebo (DART) does the rigid-body
                         # physics in-process, stepped in lockstep (simulation/gz_physics.py)
                         ('physics', 'plant')]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            check_drone_count(len(self.ids), 'v4_plant_node')
            clock_offsets = [float(x) for x in g('drone_clock_offset_s')]
            if len(clock_offsets) == 1:
                clock_offsets = clock_offsets * len(self.ids)
            if len(clock_offsets) != len(self.ids):
                raise ValueError('drone_clock_offset_s needs one value, or one per drone')
            self.clock_offset = dict(zip(self.ids, clock_offsets))
            self.seed = int(g('seed'))
            self.dt = float(g('physics_dt'))
            starts = start_layout(self.ids, self.seed, parse_starts(g('starts_json'), len(self.ids)),
                                  bounds=spawn_bounds(load_params(g('params_file'))))
            # what the windows draw: arena, geofence, overhead camera and its view (tag scale)
            from .gazebo_viewer import scene_from_params
            self.scene = scene_from_params(load_params(g('params_file')), float(g('camera_height_m')), float(g('hfov_deg')),
                                           float(g('camera_aspect')))
            self.realism_cfg = load_realism(str(g('realism_file'))) if bool(g('realism')) else None
            self.q = QuadParameters(**(physics_overrides(self.realism_cfg) if self.realism_cfg else {})).validate()
            link = LinkModel(delay_s=float(g('link_delay_s')), jitter_s=float(g('link_jitter_s')),
                             loss_prob=float(g('link_loss_prob')))
            mm = PlantMismatch(mass_scale=float(g('mass_scale')), thrust_scale=tuple(float(x) for x in g('thrust_scale')),
                               motor_tau_scale=float(g('motor_tau_scale')), drag_scale=float(g('drag_scale')),
                               hover_rc_bias=float(g('hover_rc_bias')), rc_per_mps2_scale=float(g('rc_per_mps2_scale')),
                               rc_per_rad_scale=float(g('rc_per_rad_scale')),
                               wind_mps=(float(g('wind_x')), float(g('wind_y')), 0.0),
                               gust_sd_mps=float(g('gust_sd_mps')), inertia_scale=float(g('inertia_scale')))
            fs = float(g('firmware_failsafe_s'))
            # identical seeding to executive.World so a (n, seed) pair reproduces the v4 run's plant noise
            self.physics = str(g('physics')).strip().lower()
            if self.physics not in ('plant', 'gazebo'):
                raise ValueError("physics must be 'plant' or 'gazebo'")
            Body = RigidBodyQuad
            if self.physics == 'gazebo':
                from swarm_v4.simulation.gz_physics import GzBody as Body
            self.bodies = {d: Body(starts[d], q=self.q, link=LinkModel(**{**asdict(link), 'seed': self.seed * 100 + i}),
                                            mismatch=mm, seed=self.seed * 100 + i) for i, d in enumerate(self.ids)}
            for b in self.bodies.values():
                b.failsafe_timeout_s = fs if fs > 0 else None
            self.realism = None
            if self.realism_cfg is not None:
                self.realism = Realism(self.realism_cfg, self.ids, seed=self.seed)
                if self.realism.on['physics']:
                    for b in self.bodies.values():
                        b.throttle_tau_s = float(self.realism_cfg['physics'].get('throttle_tau_s', 0.0))
                        b.throttle_backlash_rc = float(self.realism_cfg['physics'].get('throttle_backlash_rc', 0.0))
                        b.attitude_tau_s = float(self.realism_cfg['physics'].get('attitude_tau_s', 0.0))
                self.get_logger().info(self.realism.summary() + f' ({self.realism_cfg["_path"]})')
            self.gzs = None
            if self.physics == 'gazebo':
                from swarm_v4.simulation.gz_physics import GazeboSwarm
                kind0 = str(g('viewer')).lower()
                self.gzs = GazeboSwarm(self.bodies, self.ids, self.q, gui=kind0.startswith('gazebo') and kind0 != 'gazebo-direct',
                                       log=self.get_logger().info, scene=self.scene)
            self.rng = np.random.default_rng(self.seed + 4242)
            self.baro_sigma = float(g('baro_sigma_m'))
            self.baro_rw = float(g('baro_bias_rw_m_sqrt_s'))
            self.baro_lag = float(g('baro_lag_s'))
            self.baro_report_sigma = float(g('baro_report_sigma_m'))
            self.baro_bias = {d: float(self.rng.normal(0, float(g('baro_bias_init_sd_m')))) for d in self.ids}
            self.baro_hist = {d: deque(maxlen=80) for d in self.ids}
            self.faults = [f for f in parse_faults(g('faults_json')) if f['kind'] in PLANT_FAULTS]
            self.fault_log = []
            self.mission_t0 = None
            self.wall_last = None
            self.acc_t = 0.0
            self.sim_t_ros = None
            self.stall_s = 0.0
            self.rc_transport_ms = deque(maxlen=500)
            self.max_catchup = max(1, int(g('max_catchup_steps')))
            self.rtf = float(g('real_time_factor'))
            self.heading_zero = bool(g('heading_zero'))
            if not 0.05 <= self.rtf <= 2.0:
                raise ValueError('real_time_factor must be within 0.05..2')
            self.step_ms = deque(maxlen=500)
            self.rate_mark = None
            self.rate_start = 0.0
            self.achieved_rtf = None
            self.slow_warned = False
            self.paced_s = 0.0
            self.pacer = VisionPacer(max_lag_s=float(g('camera_latency_s')) + float(g('vision_max_lag_s')),
                                     enabled=bool(g('vision_pacing')))
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('v4_plant_node is the /clock source: run it with use_sim_time:=false')
            self.clock_pub = self.create_publisher(Clock, '/clock', 10) if bool(g('publish_clock')) else None

            self.gt_pub, self.rpy_pub, self.baro_pub, self.head_pub, self.tel_pub = {}, {}, {}, {}, {}
            for d in self.ids:
                self.gt_pub[d] = self.create_publisher(Odometry, f'/swarm/{d}/ground_truth', 10)
                self.rpy_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/ground_truth_rpy', 10)
                self.baro_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/baro_sample', 10)
                self.head_pub[d] = self.create_publisher(Vector3Stamped, f'/swarm/{d}/imu_heading', 10)
                self.tel_pub[d] = self.create_publisher(String, f'/swarm/{d}/telemetry', 10)
            self.status_pub = self.create_publisher(String, '/swarm/plant_status', 10)
            # all bodies in one message (drone_ids order) for the camera renderer: 1 callback instead of N
            self.truth_all_pub = self.create_publisher(PoseArray, '/sim/truth_poses', 10)
            self.create_subscription(String, '/swarm/rc_candidates', self.on_rc, 10)
            self.create_subscription(String, '/swarm/arm_cmd', self.on_arm, 10)
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            # clock synchronisation: every drone answers a GCS probe with its own clock reading
            self.time_reply_pub = {d: self.create_publisher(String, reply_topic(d), 20) for d in self.ids}
            self.create_subscription(String, PROBE_TOPIC, self.on_time_probe, 20)
            # timing signals only (never fed into the dynamics): frame in flight / frame processed
            self.create_subscription(Header, '/sim/vision_pacing/captured',
                                     lambda m: self.pacer.captured(m.stamp.sec + 1e-9 * m.stamp.nanosec,
                                                                   time.perf_counter()), 20)
            self.create_subscription(String, '/swarm/perception/detections', self.on_detections_timing, 20)

            self.viewer = None
            self.show_paths = False
            self.desired_xyz = np.full((len(self.ids), 3), np.nan)    # latest /swarm/desired_trajectory, drone order
            kind = str(g('viewer')).lower()
            if self.physics == 'gazebo' and kind.startswith('gazebo'):
                kind = 'none'          # the Gazebo window is the physics world itself (opened by GazeboSwarm)
            if kind not in ('', 'none', 'false'):
                try:
                    from .gazebo_viewer import GazeboScene
                    from .pluto_viewer import make_viewer
                    self.vad = _ViewerAdapter(len(self.ids))
                    self.show_paths = bool(g('show_paths'))
                    self.viewer = make_viewer(kind, self.ids, self.vad, show_paths=self.show_paths,
                                              trail_len=int(g('trail_len')),
                                              scene=self.scene)
                    if self.show_paths:
                        # the viewer only DRAWS the controller's current reference (never feeds anything back)
                        self.create_subscription(MultiDOFJointTrajectory, '/swarm/desired_trajectory',
                                                 self.on_desired, 10)
                    self.create_timer(1 / 30.0, self.viewer_cb)
                except Exception as e:  # cosmetic only
                    self.get_logger().error(f'viewer disabled: {e}')

            self.create_timer(self.dt, self.physics_cb)
            # sensor/truth outputs are scheduled in SIMULATED time inside physics_cb (correct rates at any RTF)
            self.sched = [[1.0 / float(g('truth_hz')), None, self.truth_cb],
                          [1.0 / float(g('baro_hz')), None, self.baro_cb],
                          [1.0 / float(g('heading_hz')), None, self.heading_cb],
                          [1.0 / float(g('telemetry_hz')), None, self.telemetry_cb]]
            self.baro_period = 1.0 / float(g('baro_hz'))
            self.create_timer(0.5, self.status_cb)
            self.get_logger().info(
                f'v4 rigid-body plant: {len(self.ids)} drones DISARMED on the ground at '
                + ', '.join(f'{d}=({starts[d][0]:.2f},{starts[d][1]:.2f})' for d in self.ids)
                + f' | link delay {link.delay_s*1e3:.0f}+-{link.jitter_s*1e3:.0f} ms loss {link.loss_prob}'
                + f' | plant faults: {[f["kind"] for f in self.faults]}')
            self.get_logger().warning(PROVISIONAL_PARAMETER_NOTE)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ------------------------------------------------------------------ inputs
        def on_rc(self, m):
            try:
                obj = json.loads(m.data)
                rc = obj.get('rc_preview', {})
            except (ValueError, AttributeError):
                return
            if 'stamp' in obj and self.sim_t_ros is not None:   # controller tick -> plant, simulated ms
                self.rc_transport_ms.append((self.sim_t_ros - float(obj['stamp'])) * 1e3)
            for d, v in rc.items():
                b = self.bodies.get(d)
                if b is None or not b.armed:
                    continue
                try:
                    b.set_rc(tuple(float(x) for x in v))
                except ValueError:
                    pass

        def on_arm(self, m):
            try:
                obj = json.loads(m.data)
                req = obj.get('drones', {})
            except (ValueError, AttributeError):
                return
            for d, arm in req.items():
                b = self.bodies.get(d)
                if b is None:
                    continue
                if arm and not b.armed:
                    b.armed = True
                    b.last_delivered_t = b.t
                    if self.realism is not None:
                        w = self.realism.on_arm(self.ids.index(d), b.t)
                        if w is not None:
                            b.link_down.append(w)
                    self.get_logger().info(f'{d} ARMED ({obj.get("source", "?")})')
                elif not arm and b.armed:
                    b.armed = False
                    self.get_logger().warning(f'{d} DISARMED ({obj.get("source", "?")}: {obj.get("reason", "")})')

        def on_detections_timing(self, m):
            """Only the frame's capture time is read: it tells the VisionPacer that frame is done."""
            try:
                self.pacer.processed(float(json.loads(m.data)['t_capture']))
            except (ValueError, KeyError, TypeError):
                pass

        def on_mission(self, m):
            if self.mission_t0 is not None:
                return
            try:
                t0 = json.loads(m.data).get('mission_t0')
            except ValueError:
                return
            if t0 is not None:
                self.mission_t0 = float(t0)
                # plant clock (body.t, starts at 0 with this node) of the mission start, for rc_blackout windows
                self.mission_t0_plant = self.bodies[self.ids[0]].t - (self.sim_now() - self.mission_t0)
                self.get_logger().info(f'mission start received; plant faults armed: {[f["kind"] for f in self.faults]}')

        # ------------------------------------------------------------------ faults (executive._apply_fault_hooks)
        def apply_faults(self):
            if self.mission_t0 is None:
                return
            rel = self.sim_now() - self.mission_t0
            for f in self.faults:
                if f.get('_done'):
                    continue
                k = f['kind']
                if k == 'rc_blackout':
                    tgt = self.ids if f.get('drone') in (None, 'all') else [f['drone']]
                    for d in tgt:
                        L = self.bodies[d].link
                        win = (self.mission_t0_plant + f['t0'], self.mission_t0_plant + f['t1'])
                        self.bodies[d].link = LinkModel(L.delay_s, L.jitter_s, L.loss_prob, tuple(L.blackout) + (win,), L.seed)
                    f['_done'] = True
                elif k == 'motor_degrade' and rel >= f['t0']:
                    b = self.bodies[f['drone']]
                    ts = list(b.mismatch.thrust_scale)
                    ts[f.get('motor', 0)] = f['scale']
                    b.mismatch = PlantMismatch(**{**asdict(b.mismatch), 'thrust_scale': tuple(ts)})
                    f['_done'] = True
                elif k == 'wind' and rel >= f['t0']:
                    for b in self.bodies.values():
                        b.mismatch = PlantMismatch(**{**asdict(b.mismatch), 'wind_mps': tuple(f['wind']),
                                                      'gust_sd_mps': f.get('gust_sd', 0.0)})
                    f['_done'] = True
                elif k == 'tilt_kick' and rel >= f['t0']:
                    if self.gzs is not None:
                        self.get_logger().warning('tilt_kick is not supported with physics:=gazebo (ignored)')
                    else:
                        self.bodies[f['drone']].angles[0] += f['angle_rad']
                    f['_done'] = True
                elif k == 'baro_jump':
                    continue        # handled inside baro_cb (persistent offset)
                if f.get('_done'):
                    self.fault_log.append((round(rel, 2), k, {a: b for a, b in f.items() if not a.startswith('_')}))
                    self.get_logger().warning(f'FAULT INJECTED t+{rel:.2f}s: {f}')

        # ------------------------------------------------------------------ physics + simulation clock
        def physics_cb(self):
            """Fixed-step physics paced by the WALL clock; simulated time advances only by steps actually taken.

            /clock (when publish_clock) is this simulated time. If the host stalls (WSL2 VM pauses of 1-2 s were
            measured on the development PC), at most `max_catchup_steps` are taken afterwards and the rest of the
            stall is dropped: simulated time simply pauses, as the standalone v4 clock does, instead of every
            consumer seeing a 2 s sensor gap."""
            w0 = time.perf_counter()
            if self.wall_last is None:
                self.wall_last = w0
                self.sim_t_ros = self.now()      # start the sim clock at the current wall time (readable stamps)
                self.publish_clock()
                return
            self.acc_t += (w0 - self.wall_last) * self.rtf
            self.wall_last = w0
            self.apply_faults()
            steps = 0
            while self.acc_t >= self.dt - 1e-6 and steps < self.max_catchup:
                if not self.pacer.may_advance(self.sim_t_ros + self.dt, w0):
                    self.paced_s += self.acc_t   # wait for the vision pipeline: simulated time pauses, as in v4
                    self.acc_t = 0.0
                    break
                if self.realism is not None:
                    bl = [self.bodies[d] for d in self.ids]
                    for i, msg in self.realism.step(bl[0].t, self.dt, bl):
                        self.get_logger().warning(f'{self.ids[i]} {msg}')
                for b in self.bodies.values():
                    b.step(self.dt)
                if self.gzs is not None:
                    self.gzs.step(self.dt)        # Gazebo integrates; state written back into the bodies
                self.sim_t_ros += self.dt
                self.acc_t -= self.dt
                steps += 1
                self.publish_clock()              # clock first: no consumer may see a sample stamped in its future
                for d, b in self.bodies.items():
                    self.baro_hist[d].append((self.sim_t_ros, float(b.p[2])))
                for s in self.sched:              # sensors / truth at their simulated-time rates
                    if s[1] is None or self.sim_t_ros + 1e-9 >= s[1]:
                        s[1] = (s[1] if s[1] is not None else self.sim_t_ros) + s[0]
                        if s[1] < self.sim_t_ros:
                            s[1] = self.sim_t_ros + s[0]
                        s[2]()
            if self.acc_t > self.dt * self.max_catchup:
                self.stall_s += self.acc_t
                self.acc_t = 0.0                 # host stall: pause simulated time
            self.measure_speed(w0)
            self.step_ms.append((time.perf_counter() - w0) * 1e3)

        def measure_speed(self, wall):
            """Achieved simulation speed = simulated seconds per wall second over the last 2 s window.

            If the machine cannot deliver the requested speed (python vision + physics + GUI), simulated time simply
            advances more slowly; this makes that visible in /swarm/plant_status and warns once."""
            if self.sim_t_ros is None:
                return
            if self.rate_mark is None:
                self.rate_mark = (wall, self.sim_t_ros)
                self.rate_start = self.sim_t_ros
                return
            dw = wall - self.rate_mark[0]
            if dw < 2.0:
                return
            self.achieved_rtf = (self.sim_t_ros - self.rate_mark[1]) / dw
            self.rate_mark = (wall, self.sim_t_ros)
            if (not self.slow_warned and self.sim_t_ros - self.rate_start > 10.0 and self.rtf >= 0.2
                    and self.achieved_rtf < 0.85 * self.rtf):
                self.slow_warned = True
                self.get_logger().info(
                    f'simulation is running at {self.achieved_rtf:.2f}x (requested {self.rtf:g}x): the clock waits for '
                    f'the python RGB-D pipeline so vision latency stays valid. That is this machine\'s top speed; '
                    f'results are valid, just slower than requested.')

        def publish_clock(self):
            if self.clock_pub is not None:
                c = Clock()
                c.clock = to_stamp(self.sim_t_ros)
                self.clock_pub.publish(c)

        def sim_now(self):
            return self.sim_t_ros if self.sim_t_ros is not None else self.now()

        def drone_time(self, d, sim_time):
            """Simulated time as read on drone d's own clock."""
            return sim_time + self.clock_offset[d]

        def on_time_probe(self, m):
            """Clock-sync probe from the GCS: every drone replies with its clock reading."""
            try:
                seq = int(json.loads(m.data)['seq'])
            except (ValueError, TypeError, KeyError):
                return
            now = self.sim_now()
            for d in self.ids:
                self.time_reply_pub[d].publish(json_msg(
                    {'seq': seq, 'drone_id': d, 'drone_time_s': self.drone_time(d, now)}))

        def truth_cb(self):
            if self.sim_t_ros is None:
                return
            stamp = to_stamp(self.sim_t_ros)
            pa = PoseArray()
            pa.header.frame_id = 'map'
            pa.header.stamp = stamp
            for d in self.ids:
                b = self.bodies[d]
                ps = Pose()
                ps.position.x, ps.position.y, ps.position.z = (float(x) for x in b.p)
                w, x, y, z = euler_to_quat(*b.angles)
                ps.orientation.w, ps.orientation.x, ps.orientation.y, ps.orientation.z = float(w), float(x), float(y), float(z)
                pa.poses.append(ps)
            self.truth_all_pub.publish(pa)
            for d, b in self.bodies.items():
                gt = Odometry()
                gt.header.frame_id = 'map'
                gt.child_frame_id = 'map'
                gt.header.stamp = stamp
                gt.pose.pose.position.x, gt.pose.pose.position.y, gt.pose.pose.position.z = (float(x) for x in b.p)
                w, x, y, z = euler_to_quat(*b.angles)
                o = gt.pose.pose.orientation
                o.w, o.x, o.y, o.z = float(w), float(x), float(y), float(z)
                gt.twist.twist.linear.x, gt.twist.twist.linear.y, gt.twist.twist.linear.z = (float(v) for v in b.v)
                gt.twist.twist.angular.x, gt.twist.twist.angular.y, gt.twist.twist.angular.z = (float(v) for v in b.rates)
                self.gt_pub[d].publish(gt)
                r = Vector3Stamped()
                r.header.frame_id = 'map'
                r.header.stamp = stamp
                r.vector.x, r.vector.y, r.vector.z = (float(a) for a in b.angles)
                self.rpy_pub[d].publish(r)

        def baro_cb(self):
            """executive.py baro model: lagged truth + random-walk bias + jump fault + white noise."""
            now = self.sim_now()
            rel = None if self.mission_t0 is None else now - self.mission_t0
            for d in self.ids:
                h = self.baro_hist[d]
                if not h:
                    return
                self.baro_bias[d] += self.rng.normal(0, self.baro_rw * math.sqrt(self.baro_period))
                ts = now - self.baro_lag
                zt = next((z for (tt, z) in reversed(h) if tt <= ts), h[0][1])
                jump = 0.0
                if rel is not None:
                    jump = sum(f.get('offset', 0.0) for f in self.faults
                               if f['kind'] == 'baro_jump' and f.get('drone') == d and rel >= f['t0'])
                zb = zt + self.baro_bias[d] + jump + float(self.rng.normal(0, self.baro_sigma))
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(self.drone_time(d, ts))     # stamped on the drone's clock
                m.vector.z = float(zb)
                m.vector.x = float('nan')                 # v4: no vario channel
                m.vector.y = self.baro_report_sigma       # sigma the GCS should use (executive: 0.04 m)
                self.baro_pub[d].publish(m)

        def heading_cb(self):
            now = self.sim_now()
            for d, b in self.bodies.items():
                m = Vector3Stamped()
                m.header.frame_id = 'map'
                m.header.stamp = to_stamp(self.drone_time(d, now))    # stamped on the drone's clock
                m.vector.z = 0.0 if self.heading_zero else float(b.angles[2])
                self.head_pub[d].publish(m)

        def telemetry_cb(self):
            """MSP_ATTITUDE-like downlink + link acknowledgement (what the supervisor may use)."""
            now = self.sim_now()
            for d, b in self.bodies.items():
                self.tel_pub[d].publish(json_msg({
                    'drone_id': d, 'stamp': now, 'roll': float(b.angles[0]), 'pitch': float(b.angles[1]),
                    'yaw': float(b.angles[2]), 'armed': bool(b.armed),
                    'link_ok': bool(b.t - b.last_delivered_t < 0.25), 'rc': [float(x) for x in b.rc],
                    **(self.realism.telemetry(self.ids.index(d)) if self.realism is not None else {})}))

        def status_cb(self):
            ms = np.array(self.step_ms) if self.step_ms else np.zeros(1)
            self.status_pub.publish(json_msg({
                'model': ('Gazebo DART rigid body + Pluto FC emulator (physics:=gazebo)' if self.gzs is not None
                          else 'v4 RigidBodyQuad 6-DoF (PROVISIONAL parameters)'),
                'armed': {d: b.armed for d, b in self.bodies.items()},
                'on_ground': int(sum(b.on_ground for b in self.bodies.values())),
                'max_tilt_deg': round(math.degrees(max(float(np.max(np.abs(b.angles[:2]))) for b in self.bodies.values())), 2),
                'touchdown_impact_speeds_m_s': {d: round(b.max_impact_speed, 3) for d, b in self.bodies.items()},
                'hard_landings': [d for d, b in self.bodies.items() if b.hard_landing],
                'rc_packets_sent': sum(b.packets_sent for b in self.bodies.values()),
                'rc_packets_lost': sum(b.packets_lost for b in self.bodies.values()),
                'faults_injected': self.fault_log,
                'sim_time_s': self.sim_t_ros, 'host_stall_paused_s': round(self.stall_s, 2),
                'real_time_factor': self.rtf,
                'achieved_real_time_factor': None if self.achieved_rtf is None else round(self.achieved_rtf, 3),
                'vision_paced_s': round(self.paced_s, 2), **self.pacer.stats(),
                'rc_transport_ms_mean': round(float(np.mean(self.rc_transport_ms)), 1) if self.rc_transport_ms else None,
                'rc_transport_ms_max': round(float(np.max(self.rc_transport_ms)), 1) if self.rc_transport_ms else None,
                'physics_tick_ms_p50': round(float(np.percentile(ms, 50)), 2),
                'physics_tick_ms_p99': round(float(np.percentile(ms, 99)), 2),
                **(self.realism.status() if self.realism is not None else {}),
                **(self.viewer.stats() if self.viewer is not None and hasattr(self.viewer, 'stats') else {})}))

        def viewer_cb(self):
            if self.viewer is None:
                return
            for i, b in enumerate(self.bodies.values()):
                self.vad.p[i] = b.p
                self.vad.q[i] = euler_to_quat(*b.angles)
                self.vad.om[i] = b.motors
            self.viewer.update(self.vad.p, self.vad.q, self.vad.om, 1 / 30.0,
                               self.desired_xyz if self.show_paths else None)

        def on_desired(self, m):
            """Remember where the controller is currently being told to fly (drawn as target ball + dark trail)."""
            r = read_traj_msg(m)
            if r is None:
                return
            for i, d in enumerate(self.ids):
                if d in r[1]:
                    self.desired_xyz[i] = r[1][d][0]

    node = V4PlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.viewer is not None:
            node.viewer.close()
        if getattr(node, 'gzs', None) is not None:
            node.gzs.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
