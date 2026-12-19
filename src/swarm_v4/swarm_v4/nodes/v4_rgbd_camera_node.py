#!/usr/bin/env python3
"""v4 simulated overhead RGB-D camera (sensor side of the truth boundary).

Ported from swarm_v4.mission/executive.py (_build_camera, calibrate, scene_at) and swarm_v4/simulation/rgbd_camera.py:
  * ray-cast RGB + metric z-depth of floor ArUco tags, marker plates on each airframe (attitude-correct),
    airframe discs, z-buffer occlusion, TRUE lens distortion + TRUE mounting tilt (unknown to the GCS)
  * PROVISIONAL depth noise (sd = a + b z^2, frame bias, edge dropout, quantisation) and timing
    (55 +- 8 ms latency, drops, burst dropouts)
  * camera-side faults: camera_blackout, marker_occlusion, depth_bias, identity_swap; hide_camera (anti-leak test)

Calibration (chessboard intrinsics, PnP extrinsics, floor-plane depth bias) runs ONLY on rendered images. Extrinsics
(2026-12-06, tag tapecal): calibration_target 'tape' (default) = the 8 corners of the white floor TAPE SQUARE on the arena
edge, no floor tags anywhere in the image (as the real rig); 'tiles' = the old 8 floor ArUco tiles (also drawn every frame).
Calibration
and publishes the ESTIMATED camera model; it is cached in ~/.ros/swarm_v4/ because it takes ~1 min.
The truth this node reads (/swarm/<id>/ground_truth) is the scene the camera looks at; nothing it publishes to
the GCS contains truth.
"""
import hashlib
import json
import math
import os
import threading
import time
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import multiprocessing as mp

import numpy as np

from .v4_common import (sim_floor_tags, parse_faults, quat_to_euler, json_msg, latched_qos, image_msg)

CAMERA_FAULTS = ('camera_blackout', 'marker_occlusion', 'depth_bias', 'identity_swap')


def _est_to_dict(est):
    return dict(intr=asdict(est.intr), C=[float(x) for x in est.C], R_cw=np.asarray(est.R_cw).tolist(),
                depth_bias_m=float(est.depth_bias_m), sigma_xy_m=float(est.sigma_xy_m),
                sigma_z_m=float(est.sigma_z_m), diag=est.diag)


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseArray
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import String, Header
    from .ros_helpers import to_stamp
    import cv2
    from swarm_v4.simulation.rgbd_camera import (Intrinsics, CameraPose, RGBDCameraSim, RGBDSensor, DepthNoiseModel,
                                              SensorTiming, Scene, Quad, Disc, PROVISIONAL_NOTE)
    from swarm_v4.simulation.rigid_body import rotation
    from swarm_v4.state_layer import rgbd_perception as P
    from . import v4_render_worker as W

    rclpy.init(args=args)

    class V4CameraNode(Node):
        def __init__(self):
            super().__init__('swarm_v4_rgbd_camera')
            for k, v in [('drone_ids', ['D1', 'D2', 'D3', 'D4']), ('seed', 1), ('camera_hz', 20.0),
                         ('width', 1280), ('height', 960), ('hfov_deg', 100.0), ('camera_height_m', 5.01),
                         ('camera_xy_m', [0.02, -0.03]), ('camera_tilt_rotvec', [0.004, -0.003, 0.0]),
                         ('lens_dist', [-0.12, 0.05, 0.001, -0.001, 0.0]),
                         ('latency_s', 0.055), ('latency_jitter_s', 0.008), ('drop_probability', 0.0),
                         ('depth_a_m', 0.005), ('depth_b_per_m', 0.002), ('depth_frame_bias_sd_m', 0.003),
                         ('depth_systematic_bias_m', 0.0), ('calibration_views', 14), ('calibration_cache', True),
                         ('render_workers', 4), ('hide_camera', False), ('faults_json', ''),
                         ('frame_id', 'rgbd_camera_optical'),
                         # extrinsic calibration target (tag tapecal): 'tape' = floor tape square (arena edge, half
                         # sizes below, centred on the tape), 'tiles' = old floor ArUco tiles
                         ('calibration_target', 'tape'), ('tape_half_x_m', 1.5), ('tape_half_y_m', 1.5),
                         ('tape_width_m', 0.05),
                         # real-camera problems (simulation/realism.py CameraRealism, config/sim_realism.yaml camera:)
                         ('realism', False), ('realism_file', '')]:
                self.declare_parameter(k, v)
            g = lambda k: self.get_parameter(k).value
            self.ids = sorted(g('drone_ids'))
            self.n = len(self.ids)
            self.seed = int(g('seed'))
            self.period = 1.0 / float(g('camera_hz'))
            self.frame_id = str(g('frame_id'))
            self.hide = bool(g('hide_camera'))
            self.true_intr = Intrinsics.from_hfov(int(g('width')), int(g('height')), float(g('hfov_deg')),
                                                  tuple(float(x) for x in g('lens_dist')))
            xy = [float(x) for x in g('camera_xy_m')]
            self.true_pose = CameraPose(np.array([xy[0], xy[1], float(g('camera_height_m'))]),
                                        np.array([float(x) for x in g('camera_tilt_rotvec')]))
            self.noise = DepthNoiseModel(a_m=float(g('depth_a_m')), b_per_m=float(g('depth_b_per_m')),
                                         frame_bias_sd_m=float(g('depth_frame_bias_sd_m')),
                                         systematic_bias_m=float(g('depth_systematic_bias_m')))
            self.base_bias = self.noise.systematic_bias_m
            self.timing = SensorTiming(latency_s=float(g('latency_s')), latency_jitter_s=float(g('latency_jitter_s')),
                                       period_s=self.period, drop_probability=float(g('drop_probability')))
            self.rng = np.random.default_rng(self.seed)
            self.faults = [f for f in parse_faults(g('faults_json')) if f['kind'] in CAMERA_FAULTS]
            self.fault_log = []
            self.mission_t0 = None

            dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.textures = {i: P.marker_plate_texture(dic, i) for i in range(self.n)}
            self.marker_of = {d: i for i, d in enumerate(self.ids)}      # physical marker table (identity_swap fault)
            # floor calibration tags scale with the camera (layout made for the 5.01 m, 100 deg 4:3 camera): the camera
            # sees them at the same image positions at any height (2026-12-05, tag scale) and field of view, x and y
            # separately (2026-12-06, tag fov87: 58 x 87 deg portrait image)
            self.tags = sim_floor_tags(float(g('camera_height_m')), float(g('hfov_deg')),
                                       float(g('height')) / float(g('width')))
            # what lies on the floor (drawn in every frame and used for the extrinsics): the tape square, or the tiles
            self.cal_target = str(g('calibration_target')).strip().lower()
            if self.cal_target not in ('tape', 'tiles'):
                raise ValueError("calibration_target must be 'tape' or 'tiles'")
            self.tape = (float(g('tape_half_x_m')), float(g('tape_half_y_m')), float(g('tape_width_m')))
            if self.cal_target == 'tape':
                self.floor = P.tape_square_scene(*self.tape).quads
            else:
                self.floor = P.floor_tag_scene(self.tags).quads
            self.hist = {d: deque(maxlen=60) for d in self.ids}
            self.cam_real = None
            if bool(g('realism')):
                from swarm_v4.simulation.realism import CameraRealism, load_realism
                self.cam_real = CameraRealism(load_realism(str(g('realism_file'))), self.ids, seed=self.seed)
                if self.cam_real.on:
                    self.get_logger().info('camera realism ON: floor tag misses, spin-up tag loss'
                                           + (f', stalls every {self.cam_real.stall_period:g} s' if self.cam_real.stall_period > 0 else ''))

            self.color_pub = self.create_publisher(Image, '/camera/rgbd/color/image_raw', 5)
            self.depth_pub = self.create_publisher(Image, '/camera/rgbd/depth/image_raw', 5)
            self.calib_pub = self.create_publisher(String, '/camera/rgbd/estimated_calibration', latched_qos())
            self.info_pub = self.create_publisher(CameraInfo, '/camera/rgbd/camera_info', latched_qos())
            self.status_pub = self.create_publisher(String, '/camera/rgbd/status', 10)
            self.capture_pub = self.create_publisher(Header, '/sim/vision_pacing/captured', 20)
            self.create_subscription(PoseArray, '/sim/truth_poses', self.on_truth_all, 20)
            self.create_subscription(String, '/swarm/mission_status', self.on_mission, 10)
            self.create_subscription(String, '/swarm/arm_cmd', self.on_arm, 10)
            self.armed_seen = set()

            self.calibrated = False
            self.calib = None
            self.calib_eval = {}
            self.pool = None
            self.workers = max(1, int(g('render_workers')))
            # each frame is split into one horizontal band per worker (see v4_render_worker: bit-identical geometry)
            self.band_edges = np.linspace(0, self.true_intr.height, self.workers + 1).astype(int)
            self.inflight = deque()
            self.next_t = None
            self.seq = 0
            self.stats = dict(frames=0, dropped=0, blackout=0, overrun=0, hidden=0, stalled=0, tags_hidden=0)
            self.render_ms = deque(maxlen=200)
            self.age_ms = deque(maxlen=200)
            self.sim = RGBDCameraSim(self.true_intr, self.true_pose)
            self.lock = threading.Lock()
            self.wake = threading.Event()
            self.running = True
            threading.Thread(target=self.calibrate, args=(int(g('calibration_views')), bool(g('calibration_cache'))),
                             daemon=True).start()
            # frames are published from a dedicated thread the moment the render is done AND the simulated
            # sensor latency has elapsed (an executor timer polling at high rate starved this node)
            threading.Thread(target=self.deliver_loop, daemon=True).start()
            self.create_timer(self.period / 2, self.capture_cb)
            self.create_timer(1.0, self.status_cb)
            self.get_logger().warning(PROVISIONAL_NOTE)

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        # ------------------------------------------------------------------ calibration
        def _cache_path(self, views):
            key = json.dumps(dict(intr=asdict(self.true_intr), C=self.true_pose.C.tolist(),
                                  tilt=self.true_pose.tilt_rotvec.tolist(), views=views, seed=self.seed,
                                  noise=asdict(self.noise),
                                  **({'target': 'tape', 'tape': list(self.tape), 'v': 2} if self.cal_target == 'tape'
                                     else {'tags': self.tags, 'v': 1})), sort_keys=True)
            h = hashlib.sha1(key.encode()).hexdigest()[:16]
            return os.path.join(os.path.expanduser('~/.ros/swarm_v4'), f'rgbd_calibration_{h}.json')

        def calibrate(self, views, use_cache):
            t0 = time.perf_counter()
            path = self._cache_path(views)
            est_d = None
            if use_cache and os.path.isfile(path):
                try:
                    with open(path) as fh:
                        est_d = json.load(fh)
                    self.get_logger().info(f'loaded cached RGB-D calibration {path}')
                except (OSError, ValueError):
                    est_d = None
            if est_d is None:
                what = ('floor TAPE SQUARE PnP (half %.2f x %.2f m, %.0f mm tape, no floor tiles)' % (
                    self.tape[0], self.tape[1], 1e3 * self.tape[2]) if self.cal_target == 'tape' else 'floor-tile PnP')
                self.get_logger().info(f'calibrating RGB-D camera on rendered targets ({views} chessboard views, '
                                       f'{what}, floor depth bias) -- about a minute, cached afterwards')
                intr, di = P.calibrate_intrinsics(self.sim, n_views=views, seed=self.seed)
                if self.cal_target == 'tape':
                    est = P.calibrate_extrinsics_tape(self.sim, intr, *self.tape, seed=self.seed)
                    fl = P.tape_square_scene(*self.tape)
                else:
                    est = P.calibrate_extrinsics(self.sim, intr, self.tags, seed=self.seed)
                    fl = P.floor_tag_scene(self.tags)
                cal_sensor = RGBDSensor(self.sim, DepthNoiseModel(**asdict(self.noise)),
                                        SensorTiming(latency_s=0, latency_jitter_s=0), seed=self.seed + 777)
                cal_sensor.next_t = 0.0
                P.calibrate_depth_bias(cal_sensor, est, lambda t: fl, 0.0)
                est.diag['intrinsic'] = {k: v for k, v in di.items() if k != 'per_view_rms_px'}
                est_d = _est_to_dict(est)
                try:
                    os.makedirs(os.path.dirname(path), exist_ok=True)
                    with open(path, 'w') as fh:
                        json.dump(est_d, fh, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
                except OSError as e:
                    self.get_logger().warning(f'could not cache calibration: {e}')
            # evaluation only (never published to the GCS topics)
            R_est = np.array(est_d['R_cw'])
            Rerr = R_est @ self.true_pose.R_cw.T
            self.calib_eval = dict(camera_position_error_m=[float(a - b) for a, b in zip(est_d['C'], self.true_pose.C)],
                                   camera_rotation_error_deg=math.degrees(float(np.linalg.norm(cv2.Rodrigues(Rerr)[0]))),
                                   depth_bias_est_m=est_d['depth_bias_m'], wall_s=round(time.perf_counter() - t0, 1))
            self.calib = est_d
            self.calib_pub.publish(json_msg({'estimated_camera': est_d, 'frame_id': self.frame_id,
                                             'note': 'ESTIMATED model from rendered calibration targets; not the true camera'}))
            info = CameraInfo()
            info.header.frame_id = self.frame_id
            info.width, info.height = est_d['intr']['width'], est_d['intr']['height']
            info.distortion_model = 'plumb_bob'
            info.d = [float(x) for x in est_d['intr']['dist']]
            fx, fy, cx, cy = (est_d['intr'][k] for k in ('fx', 'fy', 'cx', 'cy'))
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.info_pub.publish(info)
            self.pool = ProcessPoolExecutor(max_workers=self.workers, mp_context=mp.get_context('spawn'),
                                            initializer=W.init_worker,
                                            initargs=(asdict(self.true_intr), self.true_pose.C.tolist(),
                                                      self.true_pose.tilt_rotvec.tolist(), 1))
            for f in [self.pool.submit(W.ping) for _ in range(2 * self.workers)]:
                f.result()       # spawn + warm every worker (ray table) before the first real frame
            self.calibrated = True
            self.get_logger().info(
                f'RGB-D camera calibrated on the {self.cal_target}: '
                f'rot err {self.calib_eval["camera_rotation_error_deg"]:.3f} deg, '
                f'pos err {1e3*np.linalg.norm(self.calib_eval["camera_position_error_m"]):.1f} mm '
                f'(evaluation only); streaming at {1/self.period:.0f} Hz with {self.workers} render workers')

        # ------------------------------------------------------------------ truth -> scene
        def on_truth_all(self, m):
            if len(m.poses) != self.n:
                return
            st = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
            for d, ps in zip(self.ids, m.poses):
                p, o = ps.position, ps.orientation
                self.hist[d].append((st, np.array([p.x, p.y, p.z]), np.array(quat_to_euler(o.w, o.x, o.y, o.z))))

        def pose_at(self, d, t):
            h = self.hist[d]
            if t <= h[0][0]:
                return h[0][1], h[0][2]
            if t >= h[-1][0]:
                return h[-1][1], h[-1][2]
            for (t0, p0, a0), (t1, p1, a1) in zip(reversed(list(h)[:-1]), reversed(list(h)[1:])):
                if t0 <= t <= t1:
                    w = (t - t0) / max(t1 - t0, 1e-9)
                    return p0 + (p1 - p0) * w, a0 + (a1 - a0) * w
            return h[-1][1], h[-1][2]

        def rel(self, t):
            return None if self.mission_t0 is None else t - self.mission_t0

        def occluded(self, d, rel):
            return rel is not None and any(f['kind'] == 'marker_occlusion' and f.get('drone') == d and
                                           f['t0'] <= rel < f['t1'] for f in self.faults)

        def scene_at(self, t):
            rel = self.rel(t)
            sc = Scene(list(self.floor), static_count=len(self.floor), static_key='floor')
            for d, i in self.marker_of.items():
                p, ang = self.pose_at(d, t)
                R = rotation(ang)
                if not self.occluded(d, rel) and not (self.cam_real is not None and self.cam_real.hidden(d, t)):
                    sc.quads.append(Quad(p + R @ np.array([0, 0, P.MARKER_HEIGHT_ABOVE_COM_M]), R, P.MARKER_PLATE_HALF,
                                         P.MARKER_PLATE_HALF, self.textures[i], name=f'm{i}'))
                sc.discs.append(Disc(p, R[:, 2], 0.09, (70, 60, 55), name=d))
            return sc

        def on_arm(self, m):
            """Only the arm instant is used (tag lost right after motor spin-up)."""
            if self.cam_real is None:
                return
            try:
                req = json.loads(m.data).get('drones', {})
            except (ValueError, AttributeError):
                return
            for d, arm in req.items():
                if arm and d not in self.armed_seen:
                    self.armed_seen.add(d)
                    self.cam_real.arm(d, self.now())
                elif not arm:
                    self.armed_seen.discard(d)

        def on_mission(self, m):
            if self.mission_t0 is not None:
                return
            try:
                t0 = json.loads(m.data).get('mission_t0')
            except ValueError:
                return
            if t0 is not None:
                self.mission_t0 = float(t0)
                self.get_logger().info(f'mission start received; camera faults armed: {[f["kind"] for f in self.faults]}')

        def apply_faults(self, rel):
            if rel is None:
                return False
            black = False
            bias = self.base_bias
            for f in self.faults:
                k = f['kind']
                if k == 'camera_blackout' and f['t0'] <= rel < f['t1']:
                    black = True
                elif k == 'depth_bias' and f['t0'] <= rel < f['t1']:
                    bias = f['bias_m']
                elif k == 'identity_swap' and rel >= f.get('t0', -1.0) and not f.get('_done'):
                    a, b = f['a'], f['b']
                    self.marker_of[a], self.marker_of[b] = self.marker_of[b], self.marker_of[a]
                    f['_done'] = True
                    self.fault_log.append((round(rel, 2), k, f'{a}<->{b}'))
                    self.get_logger().warning(f'FAULT t+{rel:.2f}s: marker identity swap {a}<->{b}')
            self.noise.systematic_bias_m = bias
            return black

        # ------------------------------------------------------------------ streaming
        def capture_cb(self):
            if not self.calibrated or any(not self.hist[d] for d in self.ids):
                return
            now = self.now()
            if self.next_t is None:
                self.next_t = now
            if now + 1e-9 < self.next_t:
                return
            self.next_t += self.period
            if self.next_t < now:               # timer starvation: do not burst-capture to catch up
                self.next_t = now + self.period
            rel = self.rel(now)
            black = self.apply_faults(rel)
            if self.hide:
                self.stats['hidden'] += 1
                return
            if black:
                self.stats['blackout'] += 1
                return
            if self.cam_real is not None:
                self.cam_real.update(now, {d: float(self.hist[d][-1][1][2]) for d in self.ids})
                if self.cam_real.stalled(now):
                    self.stats['stalled'] += 1
                    return
                self.stats['tags_hidden'] += sum(self.cam_real.hidden(d, now) for d in self.ids)
            if self.rng.random() < self.timing.drop_probability:
                self.stats['dropped'] += 1
                return
            if len(self.inflight) >= 3:
                self.stats['overrun'] += 1
                return
            lat = max(0.0, self.timing.latency_s + float(self.rng.normal(0, self.timing.latency_jitter_s)))
            # per-frame depth bias drawn once for the whole frame (DepthNoiseModel draws it per apply() call)
            nk = asdict(self.noise)
            nk['systematic_bias_m'] += float(self.rng.normal(0, self.noise.frame_bias_sd_m))
            nk['frame_bias_sd_m'] = 0.0
            # Exposure instant = the newest truth sample (never extrapolate truth): the frame's stamp then matches
            # the pose it shows exactly; stamping `now` would hide 10-20 ms of extra latency in the timestamps.
            t_exp = min(now, min(self.hist[d][-1][0] for d in self.ids))
            scene = self.scene_at(t_exp)
            futs = [self.pool.submit(W.render_band, scene, int(a), int(b), int(self.rng.integers(1 << 31)), nk,
                                     int(self.rng.integers(1 << 31))) for a, b in zip(self.band_edges[:-1], self.band_edges[1:])]
            self.seq += 1
            with self.lock:
                self.inflight.append((self.seq, t_exp, t_exp + lat, futs))
            for f in futs:
                f.add_done_callback(lambda f: self.wake.set())
            # timing-only signal for the plant's VisionPacer (sim_pacing.py): "a frame exposed at t_exp is in flight".
            # Carries no image or truth; same stamp conversion as the image headers so the times match exactly.
            hdr = Header()
            hdr.frame_id = self.frame_id
            hdr.stamp = to_stamp(t_exp)
            self.capture_pub.publish(hdr)

        def deliver_loop(self):
            """Publish each frame at max(render done, capture + simulated latency); arrival order, like RGBDSensor.poll."""
            while self.running:
                self.wake.wait(0.01)
                self.wake.clear()
                while True:
                    now = self.now()
                    with self.lock:
                        ready = [x for x in self.inflight if all(f.done() for f in x[3])]
                        due = [x for x in ready if now + 1e-9 >= x[2]]
                        for x in due:
                            self.inflight.remove(x)
                        wait = min((x[2] - now for x in ready if x not in due), default=None)
                    for seq, t_cap, t_arr, futs in sorted(due, key=lambda x: x[2]):
                        try:
                            parts = [f.result() for f in futs]
                        except Exception as e:  # noqa: BLE001
                            self.get_logger().error(f'render failed: {e}')
                            continue
                        bgr = np.concatenate([p[0] for p in parts])
                        depth = np.concatenate([p[1] for p in parts])
                        self.render_ms.append((self.now() - t_cap) * 1e3)
                        self.age_ms.append((self.now() - t_cap) * 1e3)
                        self.color_pub.publish(image_msg(bgr, t_cap, self.frame_id, 'bgr8'))
                        self.depth_pub.publish(image_msg(depth, t_cap, self.frame_id, '32FC1'))
                        self.stats['frames'] += 1
                    if wait is None:
                        break
                    time.sleep(max(0.0, min(wait, 0.01)))

        def status_cb(self):
            rm = np.array(self.render_ms) if self.render_ms else np.zeros(1)
            am = np.array(self.age_ms) if self.age_ms else np.zeros(1)
            self.status_pub.publish(json_msg({
                'calibrated': self.calibrated, 'camera_hz': round(1 / self.period, 1), **self.stats,
                'inflight': len(self.inflight), 'render_ms_mean': round(float(rm.mean()), 1),
                'publish_age_ms_mean': round(float(am.mean()), 1), 'publish_age_ms_max': round(float(am.max()), 1),
                'hide_camera': self.hide, 'faults_applied': self.fault_log,
                **({'realism_camera_events': self.cam_real.events[-20:]} if self.cam_real is not None else {}),
                'calibration_evaluation_only': self.calib_eval}))

    node = V4CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        if node.pool is not None:
            node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
