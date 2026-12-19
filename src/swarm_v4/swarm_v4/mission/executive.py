"""Standalone end-to-end mission executive (pure Python, no ROS).

  random ground layout -> RGB-D render -> ArUco + depth reconstruction (ESTIMATED camera model)
  -> SwarmFusion (x,y,z,v, covariance, fixed-lag latency compensation) -> preflight -> staggered takeoff
  (identity check) -> settle -> Hungarian plan -> acquire (+local recovery) -> synchronised travelling wave
  -> formation transitions -> landing, with the independent FaultSupervisor in the loop and the 6-DoF plant
  behind a delayed/lossy RC link.

TRUTH BOUNDARY
  `World` owns the true rigid-body states. They flow to exactly three places: (1) the RGB-D renderer's
  Scene, (2) the simulated barometer's *sensor model*, (3) evaluation metrics. Nothing else reads them.
  Estimator, planner, controller and supervisor see only RGBDMarkerPerception output, baro packets and
  their own derived products. `MissionConfig.hide_camera=True` blacks the camera out from t=0: the mission
  MUST then refuse to arm (this is the anti-leak test).

COORDINATES / UNITS  ENU world, metres, seconds on the simulator clock (starts at 100.0 s). See
rgbd_camera.py for camera frames.
"""

from __future__ import annotations
from dataclasses import dataclass, field, asdict
from collections import deque, Counter
import json, math, time
from pathlib import Path
import numpy as np
import cv2
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.controller.core import SwarmController, Config as CtlConfig, State, Reference, Heading
from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput
from swarm_v4.state_layer.fusion import SwarmFusion
from swarm_v4.state_layer.filter_core import Packet
from swarm_v4.state_layer import rgbd_perception as P
from swarm_v4.simulation.rgbd_camera import (
    Intrinsics,
    CameraPose,
    RGBDCameraSim,
    RGBDSensor,
    DepthNoiseModel,
    SensorTiming,
    Scene,
    Quad,
    Disc,
    marker_plate_texture,
    PROVISIONAL_NOTE,
)
from swarm_v4.simulation.rigid_body import (
    RigidBodyQuad,
    QuadParameters,
    LinkModel,
    PlantMismatch,
    rotation,
    PROVISIONAL_PARAMETER_NOTE,
)
from swarm_v4.simulation.ground_vision_audit import scattered_starts
from swarm_v4.simulation.marker_vision import CameraConfig
from swarm_v4.swarm_size import check_drone_count, min_pairwise_distance
from swarm_v4.params import (load_params, mission_planner_kwargs, check_mission, controller_overrides, mission_timing,
                             supervisor_overrides, sim_params_path, start_area, spawn_bounds, takeoff as params_takeoff)

START_T = 100.0
FLOOR_TAGS = [(-2.6, -2.2), (2.6, -2.2), (-2.6, 2.2), (2.6, 2.2), (0.0, -2.7), (0.0, 2.7), (-2.7, 0.0), (2.7, 0.0)]


@dataclass
class MissionConfig:
    n: int = 6
    tasks: tuple = ('circle', 'line')
    wave_s: float = 10.0
    seed: int = 1
    physics_dt: float = 0.01
    control_dt: float = 0.02
    max_seconds: float = 120.0
    camera_height_m: float = 5.01
    camera_xy_m: tuple = (0.02, -0.03)
    camera_tilt_rotvec: tuple = (0.004, -0.003, 0.0)  # TRUE mounting tilt (unknown to the estimator)
    lens_dist: tuple = (-0.12, 0.05, 0.001, -0.001, 0.0)  # TRUE lens distortion (unknown to the estimator)
    hfov_deg: float = 100.0
    floor_tags: tuple | None = None  # 2026-12-01: surveyed floor-tag (x, y) layout for calibration; None = FLOOR_TAGS
    image_size: tuple = (1280, 960)  # 2026-12-01: rendered image (width, height); real D455 RGB = (1280, 720)
    camera_hz: float = 20.0
    sensor_timing: SensorTiming = field(default_factory=SensorTiming)
    depth_noise: DepthNoiseModel = field(default_factory=DepthNoiseModel)
    link: LinkModel = field(default_factory=lambda: LinkModel(delay_s=0.03, jitter_s=0.01, loss_prob=0.0))
    mismatch: PlantMismatch = field(default_factory=PlantMismatch)
    faults: tuple = ()
    hide_camera: bool = False  # anti-leak test: camera dark from t=0
    takeoff_stagger_s: float = 0.60  # fallback only: config/mission.yaml `takeoff` wins when present
    takeoff_speed_mps: float = 0.30  # fallback only (see above)
    params_file: str = ''  # drone/mission parameter YAML ('' = by drone count, see params.sim_params_path)
    baro_sigma_m: float = 0.02
    baro_bias_rw_m_sqrt_s: float = 0.004
    baro_lag_s: float = 0.10
    firmware_failsafe_s: float | None = 0.6  # plant-side RC-loss failsafe (ASSUMPTION, unverified)
    out_dir: str | None = None
    save_images: bool = True
    calibration_views: int = 14
    min_start_sep_m: float = 0.84
    start_bounds: float = 2.15
    starts: tuple | None = None  # explicit ground layout ((x,y),...) in id order; None = random (seeded)
    verbose: bool = False
    ctl_overrides: dict = field(default_factory=dict)  # e.g. {'vel_kp': np.array([...])}
    est_overrides: dict = field(default_factory=dict)  # filter_core.Config attributes


class World:
    """Truth side of the simulation (bodies + history for exposure-time interpolation)."""

    def __init__(self, starts, q, link, mismatch, seed, failsafe):
        self.ids = sorted(starts)
        self.bodies = {
            d: RigidBodyQuad(
                starts[d],
                q=q,
                link=LinkModel(**{**asdict(link), 'seed': seed * 100 + i}),
                mismatch=mismatch,
                seed=seed * 100 + i,
            )
            for i, d in enumerate(self.ids)
        }
        for b in self.bodies.values():
            b.failsafe_timeout_s = failsafe
        self.hist = {d: deque(maxlen=60) for d in self.ids}
        self.t = 0.0

    def record(self, t):
        for d, b in self.bodies.items():
            self.hist[d].append((t, b.p.copy(), b.angles.copy()))
        self.t = t

    def pose_at(self, d, t):
        h = self.hist[d]
        if not h:
            b = self.bodies[d]
            return b.p.copy(), b.angles.copy()
        if t <= h[0][0]:
            return h[0][1].copy(), h[0][2].copy()
        if t >= h[-1][0]:
            return h[-1][1].copy(), h[-1][2].copy()
        for (t0, p0, a0), (t1, p1, a1) in zip(h, list(h)[1:]):
            if t0 <= t <= t1:
                w = (t - t0) / max(t1 - t0, 1e-9)
                return p0 + (p1 - p0) * w, a0 + (a1 - a0) * w
        return h[-1][1].copy(), h[-1][2].copy()


class Mission:
    def __init__(self, cfg: MissionConfig):
        self.cfg = cfg
        n = cfg.n
        check_drone_count(n, 'Mission')
        self.ids = [f'D{i+1}' for i in range(n)]
        self.rng = np.random.default_rng(cfg.seed)
        self.q = QuadParameters().validate()
        if cfg.starts is not None:
            if len(cfg.starts) != n:
                raise ValueError('starts must list n positions')
            self.starts = {f'D{k+1}': np.array([float(p[0]), float(p[1]), 0.0]) for k, p in enumerate(cfg.starts)}
        else:
            self.starts = scattered_starts(
                n,
                cfg.seed,
                min_separation_m=cfg.min_start_sep_m,
                xy_bounds=spawn_bounds(load_params(sim_params_path(cfg.n, cfg.params_file)), cfg.start_bounds),
            )
        self.world = World(self.starts, self.q, cfg.link, cfg.mismatch, cfg.seed, cfg.firmware_failsafe_s)
        self.dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.textures = {
            i: P.marker_plate_texture(self.dic, i) if hasattr(P, 'marker_plate_texture') else None for i in range(n)
        }
        self.m2d = {i: d for i, d in enumerate(self.ids)}
        self.marker_of = {d: i for i, d in enumerate(self.ids)}  # physical table (may be corrupted by a fault)
        self.events = []
        self.phase = 'CALIBRATE'
        self.phase_time = Counter()
        self.faults = [dict(f) for f in cfg.faults]
        self.report = {}
        self._build_camera()

    # ------------------------------------------------------------------ camera + calibration
    def _build_camera(self):
        c = self.cfg
        self.true_intr = Intrinsics.from_hfov(width=int(c.image_size[0]), height=int(c.image_size[1]),
                                              hfov_deg=c.hfov_deg, dist=c.lens_dist)
        self.true_pose = CameraPose(
            np.array([c.camera_xy_m[0], c.camera_xy_m[1], c.camera_height_m]), np.array(c.camera_tilt_rotvec)
        )
        self.sim = RGBDCameraSim(self.true_intr, self.true_pose)
        self.sensor = RGBDSensor(
            self.sim,
            c.depth_noise,
            SensorTiming(**{**asdict(c.sensor_timing), 'period_s': 1.0 / c.camera_hz}),
            seed=c.seed,
        )
        self._base_noise = asdict(c.depth_noise)

    def calibrate(self):
        c = self.cfg
        t0 = time.perf_counter()
        intr, di = P.calibrate_intrinsics(self.sim, n_views=c.calibration_views, seed=c.seed)
        tags = list(c.floor_tags or FLOOR_TAGS)
        est = P.calibrate_extrinsics(self.sim, intr, tags, seed=c.seed)
        fl = P.floor_tag_scene(tags)
        # calibration sensor: independent noise realisation, no drones in the arena
        cal_sensor = RGBDSensor(
            self.sim,
            DepthNoiseModel(**self._base_noise),
            SensorTiming(latency_s=0, latency_jitter_s=0),
            seed=c.seed + 777,
        )
        cal_sensor.next_t = 0.0
        b = P.calibrate_depth_bias(cal_sensor, est, lambda t: fl, 0.0)
        self.est_cam = est
        # evaluation-only: compare with truth (never fed back)
        Rerr = est.R_cw @ self.true_pose.R_cw.T
        rot_deg = math.degrees(float(np.linalg.norm(cv2.Rodrigues(Rerr)[0])))
        self.calibration = dict(
            intrinsics_est=dict(fx=intr.fx, fy=intr.fy, cx=intr.cx, cy=intr.cy, dist=list(intr.dist)),
            intrinsics_true=dict(
                fx=self.true_intr.fx, cx=self.true_intr.cx, cy=self.true_intr.cy, dist=list(self.true_intr.dist)
            ),
            intrinsic_diag={k: v for k, v in di.items() if k != 'per_view_rms_px'},
            extrinsic_diag=est.diag,
            camera_position_error_m=[float(x) for x in (est.C - self.true_pose.C)],
            camera_rotation_error_deg=rot_deg,
            depth_bias_est_m=b,
            depth_bias_true_injected_m=c.depth_noise.systematic_bias_m,
            wall_s=time.perf_counter() - t0,
            note='Calibration ran on simulator-rendered targets: validates the algorithms, not a physical lens.',
        )
        self.events.append(
            (0.0, 'CALIBRATED', f"rot_err={rot_deg:.3f}deg pos_err={np.linalg.norm(est.C-self.true_pose.C)*1e3:.1f}mm")
        )

    # ------------------------------------------------------------------ scene
    def scene_at(self, t):
        sc = Scene(list(self._floor_quads))
        for d, i in self.marker_of.items():
            p, ang = self.world.pose_at(d, t)
            R = rotation(ang)
            if not self._occluded(d, t):
                sc.quads.append(
                    Quad(
                        p + R @ np.array([0, 0, P.MARKER_HEIGHT_ABOVE_COM_M]),
                        R,
                        P.MARKER_PLATE_HALF,
                        P.MARKER_PLATE_HALF,
                        self.textures[i],
                        name=f'm{i}',
                    )
                )
            sc.discs.append(Disc(p, R[:, 2], 0.09, (70, 60, 55), name=d))
        return sc

    def _occluded(self, d, t):
        for f in self.faults:
            if f['kind'] == 'marker_occlusion' and f.get('drone') == d and f['t0'] <= t - START_T < f['t1']:
                return True
        return False

    # ------------------------------------------------------------------ main run
    def run(self):
        cfg = self.cfg
        wall0 = time.perf_counter()
        self.calibrate()
        self._floor_quads = P.floor_tag_scene(list(self.cfg.floor_tags or FLOOR_TAGS)).quads
        ids = self.ids
        n = cfg.n
        q = self.q
        bodies = self.world.bodies
        # drone/mission parameters: config/mission.yaml, or sim_scaling.yaml for 5-10 drones (same file and same mapping as the ROS nodes)
        params = load_params(sim_params_path(cfg.n, cfg.params_file))
        self.params = params
        climb, climb_accel, stagger = params_takeoff(params, speed=cfg.takeoff_speed_mps,
                                                     stagger=cfg.takeoff_stagger_s)
        x0, x1, y0, y1 = start_area(params)
        pcfg = PlannerConfig(**mission_planner_kwargs(params))
        for note in check_mission(pcfg, cfg.tasks, params):
            self.events.append((0.0, 'WAVE_RAMP_ADJUSTED', note))
        cam_cfg = CameraConfig(
            camera_z_m=cfg.camera_height_m, horizontal_fov_deg=cfg.hfov_deg, marker_side_m=P.MARKER_SIDE_M,
            width=int(cfg.image_size[0]), height=int(cfg.image_size[1]),
        )
        pcfg.camera_wave_bounds_xy = cam_cfg.visible_bounds(
            pcfg.hover_z + pcfg.wave_amplitude,
            buffer_m=P.MARKER_SIDE_M * mission_timing(params)['camera_view_buffer_frac'],   # same key as hardware
        )
        self.pcfg = pcfg
        planner = SwarmPlanner(pcfg)
        ctl = SwarmController(
            CtlConfig(
                hover_rc=q.assumed_hover_rc,
                rc_per_rad_roll=q.rc_per_rad,
                rc_per_rad_pitch=q.rc_per_rad,
                rc_per_mps2_thrust=q.rc_per_mps2,
                **{
                    **controller_overrides(params),
                    **{
                        k: (np.array(v, float) if isinstance(v, (list, tuple)) else v)
                        for k, v in cfg.ctl_overrides.items()
                    },
                },
            )
        )
        fusion = SwarmFusion(ids, whycon_weight=0.0, use_imu_accel=False, use_vario=False, xy_from=('rgbd',))
        for k_, v_ in cfg.est_overrides.items():
            setattr(fusion.cfg, k_, v_)
        perception = P.RGBDMarkerPerception(self.est_cam, self.m2d)
        sup = FaultSupervisor(ids, SupervisorConfig(**supervisor_overrides(params)))
        # simulation value, differs from mission_timing.takeoff_identity (hardware): IdentityMonitor defaults
        ident = P.IdentityMonitor(ids)
        mt = mission_timing(params)
        self.planner = planner
        self.fusion = fusion
        self.sup = sup
        self.perception = perception
        # ---- state ------------------------------------------------------------------------
        phase = 'DISCOVER'
        self.phase = phase
        last_det = {d: None for d in ids}
        preflight_ok = 0
        home = {}
        takeoff_t0 = None
        t_start_d = {}
        settle_since = None
        task_i = 0
        wave_t0 = None
        wave_log = {}
        zlog = {}
        gtlog = {}
        gstop = {}
        resume_count = 0
        blocked_ticks = 0
        nominal_phase_for_ctl = 'DISCOVER'
        resume_pending = False
        wave_epoch = 0
        baro_bias = {d: float(self.rng.normal(0, 0.04)) for d in ids}
        baro_next = START_T
        baro_hist = {d: deque(maxlen=60) for d in ids}
        steps = int(round(cfg.max_seconds / cfg.physics_dt))
        cevery = int(round(cfg.control_dt / cfg.physics_dt))
        tick_wall = []
        ctl_counts = Counter()
        planner_counts = Counter()
        tiers = Counter()
        min_sep = math.inf
        min_sep_t = None
        contact_ticks = 0
        clr_viol_ticks = 0
        max_tilt = 0.0
        est_err = []
        trk_err = []
        last_refs = None
        telemetry = []
        landed_t = None
        images = {}
        wall_perception = []
        emergency_ticks = 0
        fused = {}
        stop_reason = None
        outcome = 'RUNNING'
        self._last_diag = None
        # v5 supervisor side channels: the drone's own baro, raw camera fixes, the controller's last result
        baro_last = {}
        det_last = {}
        last_ctl_ok = None
        last_ctl_reason = ''
        last_ctl_excl = {}
        last_ctl_cmds = {}
        last_ctl_rc = {}
        last_flown_refs = {}
        fallback_ticks = Counter()
        self.sensor.next_t = START_T
        for k in range(steps):
            now = START_T + k * cfg.physics_dt
            rel = now - START_T
            self.world.record(now)
            self._apply_fault_hooks(rel, bodies, ids)
            # ---- baro ----------------------------------------------------------------------
            for d in ids:
                baro_hist[d].append((now, float(bodies[d].p[2])))
            if now + 1e-9 >= baro_next:
                baro_next += 0.05
                for d in ids:
                    baro_bias[d] += self.rng.normal(0, cfg.baro_bias_rw_m_sqrt_s * math.sqrt(0.05))
                    ts = now - cfg.baro_lag_s
                    zt = next((z for (tt, z) in reversed(baro_hist[d]) if tt <= ts), baro_hist[d][0][1])
                    jump = sum(
                        f.get('offset', 0.0)
                        for f in self.faults
                        if f['kind'] == 'baro_jump' and f.get('drone') == d and rel >= f['t0']
                    )
                    zb = zt + baro_bias[d] + jump + float(self.rng.normal(0, cfg.baro_sigma_m))
                    baro_last[d] = (ts, zb)
                    fusion.swarm.add(
                        d,
                        Packet('baro', ts, now, (math.nan, math.nan, zb), (0.06, 0.06, 0.04), seq=fusion._next()),
                        now,
                    )
            # ---- camera ---------------------------------------------------------------------
            if self.sensor.due(now):
                if cfg.hide_camera:
                    self.sensor.next_t += 1.0 / cfg.camera_hz
                else:
                    self.sensor.capture(self.scene_at, now)
            for fr in self.sensor.poll(now):
                tw = time.perf_counter()
                meas = perception.process(fr)
                wall_perception.append((time.perf_counter() - tw) * 1e3)
                for m in meas:
                    pos = m.position.copy()
                    for f in self.faults:
                        if f['kind'] == 'outlier_packet' and f.get('drone') == m.drone_id and f['t0'] <= rel < f['t1']:
                            pos = pos + np.array(f['offset_m'], float)
                    fusion.add_camera_detection(
                        m.drone_id,
                        t_capture=m.t_capture,
                        t_receive=now,
                        point_map_m=pos,
                        sigma_m=tuple(m.sigma),
                        marker_type='rgbd',
                        quality=max(m.quality, 0.3),
                        now=now,
                    )
                    last_det[m.drone_id] = now
                    det_last[m.drone_id] = (float(m.t_capture), pos.copy())
                if phase == 'DISCOVER' and 'first_overlay' not in images:
                    images['first_rgb'] = fr.bgr
                    images['first_depth'] = P.depth_to_colormap(fr.depth_m)
                    images['first_overlay'] = perception.overlay(fr, meas)
                if phase == 'WAVE' and 'wave_overlay' not in images:
                    images['wave_rgb'] = fr.bgr
                    images['wave_depth'] = P.depth_to_colormap(fr.depth_m)
                    images['wave_overlay'] = perception.overlay(fr, meas)
                if phase == 'DISCOVER':
                    ok = len({m.drone_id for m in meas}) == n
                    preflight_ok = preflight_ok + 1 if ok else 0
            # ---- control tick -----------------------------------------------------------------
            if k % cevery == 0:
                ts0 = time.perf_counter()
                fused = {d: fusion.get_state(d, now, command_delay_s=0.03) for d in ids}
                if phase != 'DISCOVER':
                    for d in ids:
                        ident.observe(d, now, float(fused[d].position[2]))
                att = {
                    d: (float(bodies[d].angles[0]), float(bodies[d].angles[1])) for d in ids
                }  # MSP_ATTITUDE-like telemetry
                armed = {d: bodies[d].armed for d in ids}
                # ===== phase machine ==========================================================
                if phase == 'DISCOVER':
                    if rel > 3.0 and preflight_ok < 5:
                        stop_reason = 'PREFLIGHT_MARKERS_NOT_ACQUIRED_WITHIN_3S'
                        outcome = 'PREFLIGHT_REJECTED'
                        break
                    if preflight_ok >= 5 and all(
                        max(fused[d].pos_sigma) < 0.025 and fused[d].status in ('TRACKING', 'PREDICTED') for d in ids
                    ):
                        obs = {d: fused[d].position.copy() for d in ids}
                        mind = min_pairwise_distance([obs[d][:2] for d in ids], default=math.inf)
                        within = all(x0 < p[0] < x1 and y0 < p[1] < y1 for p in obs.values())
                        grounded = all(abs(p[2]) < 0.08 for p in obs.values())
                        why = None
                        if mind < cfg.min_start_sep_m - 0.05:
                            why = f'PREFLIGHT_START_SPACING {mind:.3f}'
                        elif not within:
                            why = f'PREFLIGHT_GROUND_GEOFENCE start x {x0:+.2f}..{x1:+.2f} y {y0:+.2f}..{y1:+.2f}'
                        elif not grounded:
                            why = 'PREFLIGHT_NOT_ON_GROUND'
                        else:
                            try:
                                choose_formation(
                                    np.array([[*obs[d][:2], pcfg.hover_z] for d in ids]), cfg.tasks[0], pcfg
                                )
                            except ValueError as ex:
                                why = 'PREFLIGHT_FORMATION_FOV ' + str(ex)
                        if why:
                            stop_reason = why
                            outcome = 'PREFLIGHT_REJECTED'
                            break
                        home = {d: obs[d][:2].copy() for d in ids}
                        takeoff_t0 = now
                        for i, d in enumerate(ids):
                            t_start_d[d] = takeoff_t0 + i * stagger
                        phase = 'TAKEOFF'
                        self.events.append((rel, 'ARM_AFTER_PREFLIGHT', f'min_ground_sep={mind:.3f}'))
                        images['preflight_overlay'] = images.get('first_overlay')
                if phase in ('TAKEOFF', 'SETTLE'):
                    for d in ids:
                        if now >= t_start_d[d] - 1e-9 and not bodies[d].armed and d not in sup.disarmed:
                            bodies[d].armed = True
                            bodies[d].last_delivered_t = bodies[d].t
                            ident.commanded(d, now)
                    bad = ident.evaluate(now)
                    if bad:
                        sup.request_land(now, fused, f'IDENTITY_MISMATCH {bad}')
                        self.events.append((rel, 'IDENTITY_MISMATCH', str(bad)))
                        phase = 'LAND'
                    # base_s = mission_timing.takeoff_timeout.base_s (same as hardware); the hardware extra_s /
                    # per_drone_s ramp term is not used here: simulation value, differs from mission_timing.takeoff_timeout
                    elif phase == 'TAKEOFF' and rel > mt['takeoff_timeout']['base_s'] + stagger * n:
                        sup.request_land(now, fused, 'TAKEOFF_TIMEOUT')
                        phase = 'LAND'
                    # simulation value, differs from mission_timing.takeoff_altitude_band_m (hardware)
                    elif phase == 'TAKEOFF' and all(abs(fused[d].position[2] - pcfg.hover_z) < 0.10 for d in ids):
                        phase = 'SETTLE'
                        settle_since = None
                        self.events.append((rel, 'ALTITUDE_REACHED', ''))
                    if phase == 'SETTLE':
                        stable = all(
                            np.linalg.norm(fused[d].velocity) < mt['settle']['speed_m_s']
                            and np.linalg.norm(fused[d].position - np.array([*home[d], pcfg.hover_z]))
                            < mt['settle']['tol_m']
                            for d in ids
                        )
                        if stable:
                            settle_since = settle_since if settle_since is not None else now
                            if now - settle_since > mt['settle']['dwell_s']:
                                phase = 'PLAN'
                        else:
                            settle_since = None
                        # min_since_takeoff_s = same key as hardware; the hardware base_s + per_drone_s term after
                        # ALTITUDE_REACHED is not used here: simulation value, differs from mission_timing.settle_timeout
                        if rel - (takeoff_t0 - START_T) > mt['settle_timeout']['min_since_takeoff_s']:
                            sup.request_land(now, fused, 'SETTLE_TIMEOUT')
                            phase = 'LAND'
                if phase == 'PLAN':
                    for d in ids:
                        self._feed_planner(planner, fused[d])
                    planner.request(cfg.tasks[task_i], ids=ids)
                    res = planner.plan_now(now)
                    if res.status != 'ACQUIRE':
                        sup.request_land(now, fused, 'PLAN_FAILED ' + str(res.info))
                        phase = 'LAND'
                    else:
                        phase = 'ACQUIRE'
                        self.events.append((rel, 'HUNGARIAN_PLAN_ACCEPTED', cfg.tasks[task_i]))
                        acq_t0 = now
                # ===== references ============================================================
                refs = None
                ctl_phase = phase
                t_exec = now + ctl.cfg.intended_command_delay_s
                if phase in ('TAKEOFF', 'SETTLE'):
                    refs = {}
                    for d in ids:
                        tau = max(0.0, now - t_start_d[d])
                        z_, vz_, az_ = self._takeoff_profile(tau, pcfg.hover_z, climb, climb_accel)
                        refs[d] = Reference(
                            d, np.array([*home[d], z_]), np.array([0, 0, vz_]), np.array([0, 0, az_]), t_exec, now
                        )
                elif phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE') and sup.swarm_mode == 'CONTINUE':
                    for d in ids:
                        self._feed_planner(planner, fused[d])
                    out = planner.step(now)
                    planner_counts[out.status] += 1
                    if out.status == 'RECOVERY' and out.info.get('replan_ready'):
                        rr = planner.replan_after_recovery(now)
                        if rr.status == 'ACQUIRE':
                            self.events.append((rel, 'LOCAL_RECOVERY_REPLAN_SAME_SLOTS', ''))
                            out = planner.step(now)
                        else:
                            out = rr
                    if out.status in ('BLOCKED', 'REPLAN_REQUIRED'):
                        sup.request_hold(now, fused, f'PLANNER {out.status}: {out.info.get("reason")}')
                        self.events.append((rel, 'PLANNER_FAULT_HOLD', str(out.info.get('reason'))))
                    elif out.setpoints:
                        refs = {
                            d: Reference(d, r.position, r.velocity, r.acceleration, r.stamp, now)
                            for d, r in out.setpoints.items()
                        }
                        phase = out.status
                        if phase == 'WAVE' and wave_t0 is None:
                            wave_t0 = now
                            self.events.append((rel, 'WAVE_STARTED', cfg.tasks[task_i]))
                        if phase == 'WAVE' and now - wave_t0 >= cfg.wave_s and planner.stop_tau is None:
                            planner.stop()
                            gstop[(task_i, wave_epoch)] = float(planner.wave_tau)
                            self.events.append((rel, 'WAVE_STOP_REQUESTED', ''))
                        if phase == 'COMPLETE':
                            task_i += 1
                            wave_t0 = None
                            if task_i < len(cfg.tasks):
                                self.events.append((rel, 'FORMATION_TRANSITION', cfg.tasks[task_i]))
                                planner.request(cfg.tasks[task_i], ids=planner.ids)
                                res = planner.plan_now(now)
                                if res.status != 'ACQUIRE':
                                    sup.request_land(now, fused, 'TRANSITION_PLAN_FAILED ' + str(res.info))
                                    phase = 'LAND'
                                else:
                                    phase = 'ACQUIRE'
                            else:
                                sup.request_land(now, fused, 'MISSION_COMPLETE_LANDING')
                                phase = 'LAND'
                                self.events.append((rel, 'LANDING_STARTED', ''))
                        last_refs = out.setpoints
                        if out.status == 'WAVE':
                            g = float(out.info['global_wave_time_s'])
                            seg = (task_i, wave_epoch)
                            gtlog.setdefault(seg, []).append((now, g))
                            for d in planner.ids:  # survivors only: a drone dropped on resume has no slot (KeyError)
                                nom = planner._wave_reference(
                                    d, g, now + 0.03
                                )  # nominal GLOBAL wave, no per-drone offset
                                wave_log.setdefault((seg, d), []).append((g, float(nom.position[2])))
                # ===== supervisor ===========================================================
                # (update() never raises: an internal supervisor error lands the swarm by itself)
                dec = sup.update(
                    SupervisorInput(
                        now,
                        phase,
                        fused,
                        last_det,
                        self._last_diag,
                        att,
                        {d: (bodies[d].t - bodies[d].last_delivered_t < 0.25) for d in ids},
                        armed,
                        controller_ok=last_ctl_ok,
                        controller_reason=last_ctl_reason,
                        controller_excluded=last_ctl_excl or None,
                        commands=last_ctl_cmds,
                        rc=last_ctl_rc,
                        refs=last_flown_refs,
                        baro=dict(baro_last),
                        detections=dict(det_last),
                        # the takeoff identity verdict stays alive after an early LAND (it used to stop with TAKEOFF)
                        identity_suspects=ident.evaluate(now) if takeoff_t0 is not None else None,
                    )
                )
                for r in dec.new_faults:
                    self.events.append(
                        (
                            rel,
                            ('INFO_' if r.severity == 'INFO' else 'FAULT_') + r.kind,
                            f'{r.severity} {r.drone} {r.detail}',
                        )
                    )
                # v5: the controller only ever sees the drones the supervisor still trusts it with (dec.ctrl_ids);
                # a blind / identity-suspect / link-lost / crashed drone can no longer block everyone else.
                ctrl_set = set(dec.ctrl_ids)
                fused_ctl = {d: fused[dec.state_remap.get(d, d)] for d in ids}  # identity-swap re-map (else identity)
                if dec.swarm_mode != 'CONTINUE':
                    if phase not in ('LAND',) and dec.swarm_mode == 'LAND':
                        phase = 'LAND'
                    refs = {}
                    for d in ids:
                        if d not in ctrl_set:
                            continue
                        if d in dec.overrides:
                            p, v, a = dec.overrides[d]
                            refs[d] = Reference(d, p, v, a, t_exec, now)
                        else:
                            refs[d] = Reference(d, fused_ctl[d].position.copy(), np.zeros(3), np.zeros(3), t_exec, now)
                    ctl_phase = dec.controller_phase
                elif refs is not None:
                    for d, (p, v, a) in dec.overrides.items():
                        refs[d] = Reference(d, p, v, a, t_exec, now)
                    refs = {d: r for d, r in refs.items() if d in ctrl_set}
                last_flown_refs = {d: r.p.copy() for d, r in refs.items()} if refs else {}
                for d in dec.disarm:
                    if bodies[d].armed:
                        bodies[d].armed = False
                # resume after a cleared HOLD
                if dec.resume_ok and sup.swarm_mode == 'HOLD' and phase in ('TAKEOFF', 'SETTLE'):
                    resume_count += 1
                    if resume_count > 3:
                        sup.request_land(now, fused, 'TOO_MANY_RESUMES')
                        phase = 'LAND'
                    else:
                        for d in ids:  # re-base each ramp on the current estimated height (no reference jump)
                            if bodies[d].armed:
                                lo, hi = 0.0, 60.0
                                for _ in range(40):
                                    mid = 0.5 * (lo + hi)
                                    if (
                                        self._takeoff_profile(mid, pcfg.hover_z, climb, climb_accel)[0]
                                        < fused[d].position[2]
                                    ):
                                        lo = mid
                                    else:
                                        hi = mid
                                t_start_d[d] = now - 0.5 * (lo + hi)
                        sup.release_hold()
                        self.events.append((rel, 'RESUMED_TAKEOFF_AFTER_HOLD', ''))
                if dec.resume_ok and sup.swarm_mode == 'HOLD' and phase in ('ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE'):
                    resume_count += 1
                    survivors = [d for d in ids if d not in dec.disarm and dec.drone_mode[d] != 'LAND']
                    for d in ids:
                        self._feed_planner(planner, fused[d])
                    if resume_count > 3:
                        sup.request_land(now, fused, 'TOO_MANY_RESUMES')
                        phase = 'LAND'
                    else:
                        rr = planner.resume_after_hold(now, survivors)
                        if rr.status == 'ACQUIRE':
                            sup.release_hold()
                            phase = 'ACQUIRE'
                            wave_t0 = None
                            wave_epoch += 1
                            self.events.append((rel, 'RESUMED_AFTER_HOLD', f'survivors={survivors}'))
                        else:
                            sup.request_land(now, fused, 'RESUME_FAILED ' + str(rr.info))
                            phase = 'LAND'
                # ===== controller ============================================================
                ro = None
                if refs:
                    state = {
                        d: State(
                            d,
                            s.position,
                            s.velocity,
                            s.raw.control_time,
                            now,
                            float(max(s.pos_sigma)),
                            True,
                            s.status,
                            float(max(s.vel_sigma)),
                        )
                        for d, s in fused_ctl.items()
                        if d in refs
                    }
                    headings = {d: Heading(0.0, now, now) for d in ids}
                    ro = ctl.step(now, state, refs, headings, ctl_phase)
                    ctl_counts[ro.status] += 1
                    if ro.status == 'SAFE_CANDIDATE':
                        blocked_ticks = 0
                        self._last_diag = ro.diagnostics
                        tiers[(ctl_phase, ro.diagnostics.get('tier', 0))] += 1
                        if ro.diagnostics.get('emergency'):
                            emergency_ticks += 1
                    else:
                        blocked_ticks += 1
                        self._last_diag = None
                    # the controller-block escalation (HOLD / LAND / open-loop time limit) lives in the supervisor now
                    last_ctl_ok = ro.status == 'SAFE_CANDIDATE'
                    last_ctl_reason = ro.reason
                    last_ctl_excl = dict(ro.excluded)
                    last_ctl_cmds = {d: c_.accel.copy() for d, c_ in ro.commands.items()} if last_ctl_ok else {}
                    last_ctl_rc = {d: c_.rc for d, c_ in ro.commands.items()} if last_ctl_ok else {}
                elif refs is not None or dec.fallback_rc:
                    last_ctl_ok, last_ctl_reason = None, 'NO_DRONE_UNDER_CLOSED_LOOP_CONTROL'
                    last_ctl_excl = {}
                # ---- RC dispatch: supervisor fallback RC wins; then the controller; open-loop level hover only
                #      for controller drones while it is blocked (the supervisor time-limits that) -------------------
                if refs is not None or dec.fallback_rc:
                    for d in ids:
                        if not bodies[d].armed:
                            continue
                        if d in dec.fallback_rc:
                            bodies[d].set_rc(dec.fallback_rc[d])
                            fallback_ticks[d] += 1
                        elif ro is not None and ro.status == 'SAFE_CANDIDATE' and d in ro.commands:
                            bodies[d].set_rc(ro.commands[d].rc)
                        elif d in ctrl_set:
                            # F2 (as controller/ros_node.py): blocked / excluded -> learned trim + velocity damping
                            # (was bare level hover RC) until the supervisor's fallback takes the drone over
                            fs = fused_ctl.get(d)
                            st = None if fs is None else State(d, fs.position, fs.velocity, now, now, 0.0)
                            rc_h = ctl.damped_hold_rc(d, st, Heading(0.0, now, now), now, ctl_phase if refs else 'HOLD')
                            bodies[d].set_rc(rc_h)  # ctl.cfg.hover_rc is q.assumed_hover_rc
                if phase == 'WAVE' and gtlog.get((task_i, wave_epoch)):
                    for d in ids:
                        zlog.setdefault(((task_i, wave_epoch), d), []).append((now, float(bodies[d].p[2])))
                tick_wall.append((time.perf_counter() - ts0) * 1e3)
                if k % int(round(0.2 / cfg.physics_dt)) == 0:
                    for d in ids:
                        telemetry.append(
                            [
                                round(rel, 3),
                                phase,
                                d,
                                *[round(float(x), 4) for x in bodies[d].p],
                                *[round(float(x), 4) for x in fused[d].position],
                                round(float(bodies[d].rc[3]), 1),
                                sup.mode[d],
                            ]
                        )
            self.phase = phase
            self.phase_time[phase] += cfg.physics_dt
            # ---- physics --------------------------------------------------------------------
            for b in bodies.values():
                b.step(cfg.physics_dt)
            # ---- truth metrics (EVALUATION ONLY) ---------------------------------------------
            if phase != 'DISCOVER':
                flying = [d for d in ids if bodies[d].p[2] > 0.15]
                for i, a in enumerate(ids):
                    for b_ in ids[i + 1 :]:
                        dist = float(np.linalg.norm(bodies[a].p - bodies[b_].p))
                        if bodies[a].p[2] > 0.05 or bodies[b_].p[2] > 0.05:
                            if dist < min_sep:
                                min_sep = dist
                                min_sep_t = rel
                            if dist < 0.20:
                                contact_ticks += 1
                            if dist < 0.36:
                                clr_viol_ticks += 1
                for d in ids:
                    max_tilt = max(max_tilt, float(np.max(np.abs(bodies[d].angles[:2]))))
                if last_refs:
                    for d, r in last_refs.items():
                        trk_err.append(float(np.linalg.norm(bodies[d].p - r.position)))
                if fused:
                    for d in ids:
                        est_err.append(float(np.linalg.norm(bodies[d].p - fused[d].position)))
            if phase == 'LAND' and all(sup.mode[d] == 'DISARMED' for d in ids):
                landed_t = rel
                outcome = 'COMPLETED' if not self._had_fault_land(sup) else 'FAULT_LANDING_COMPLETED'
                break
            if phase == 'LAND' and rel > cfg.max_seconds - 1:
                break
        else:
            stop_reason = 'MAX_SECONDS_REACHED'
        if outcome == 'RUNNING':
            outcome = 'TIMEOUT' if stop_reason == 'MAX_SECONDS_REACHED' else 'ENDED'
        sim_s = (k + 1) * cfg.physics_dt
        # ---- wave synchronisation metric (truth-based, evaluation only) -------------------
        sync = self._wave_sync(wave_log, zlog, gtlog, gstop)
        hard = [b for b in bodies.values() if b.hard_landing]
        self.report = dict(
            config=dict(
                n=cfg.n,
                tasks=list(cfg.tasks),
                wave_s=cfg.wave_s,
                seed=cfg.seed,
                link=asdict(cfg.link),
                mismatch=asdict(cfg.mismatch),
                faults=list(cfg.faults),
                camera_hz=cfg.camera_hz,
                hide_camera=cfg.hide_camera,
            ),
            outcome=outcome,
            stop_reason=stop_reason,
            sim_seconds=round(sim_s, 2),
            landed_s=landed_t,
            events=[(round(t, 3), a, b) for t, a, b in self.events],
            faults_logged=[asdict(f) for f in sup.faults],
            supervisor_stats=sup.stats,
            supervisor_final_modes=dict(sup.mode),
            supervisor_final_authority=dict(sup.auth),
            supervisor_fallback_rc_ticks=dict(fallback_ticks),
            supervisor_state_remap=dict(sup.remap),
            min_true_center_separation_m=None if min_sep == math.inf else round(min_sep, 4),
            min_sep_time_s=min_sep_t,
            body_contact_ticks_lt_0p20m=contact_ticks,
            clearance_violation_ticks_lt_0p36m=clr_viol_ticks,
            max_true_tilt_deg=round(math.degrees(max_tilt), 2),
            mean_tracking_error_m=round(float(np.mean(trk_err)), 4) if trk_err else None,
            p95_tracking_error_m=round(float(np.percentile(trk_err, 95)), 4) if trk_err else None,
            mean_estimation_error_m=round(float(np.mean(est_err)), 4) if est_err else None,
            p99_estimation_error_m=round(float(np.percentile(est_err, 99)), 4) if est_err else None,
            wave_sync=sync,
            touchdown_impact_speeds_m_s={d: round(b.max_impact_speed, 3) for d, b in bodies.items()},
            hard_landings=[d for d, b in bodies.items() if b.hard_landing],
            controller_status_counts=dict(ctl_counts),
            controller_tier_counts_by_phase={f'{a[0]}:tier{a[1]}': b for a, b in sorted(tiers.items())},
            controller_emergency_ticks=emergency_ticks,
            planner_status_counts=dict(planner_counts),
            phase_seconds={a: round(b, 2) for a, b in self.phase_time.items()},
            perception=dict(
                frames=perception.stats.frames,
                detections=perception.stats.detections,
                rejected=perception.stats.rejected,
                unknown_ids=perception.stats.unknown_ids,
                sync_dropped=perception.stats.frames_dropped_sync,
                sensor_dropped_frames=self.sensor.dropped,
                mean_render_ms=round(float(np.mean(self.sensor.render_ms)), 1) if self.sensor.render_ms else None,
                mean_perception_ms=round(float(np.mean(wall_perception)), 1) if wall_perception else None,
            ),
            calibration=self.calibration,
            rc_link=dict(
                packets_sent=sum(b.packets_sent for b in bodies.values()),
                packets_lost=sum(b.packets_lost for b in bodies.values()),
            ),
            timing_ms=dict(
                control_tick_mean=round(float(np.mean(tick_wall)), 2) if tick_wall else None,
                control_tick_p99=round(float(np.percentile(tick_wall, 99)), 2) if tick_wall else None,
                control_tick_max=round(float(np.max(tick_wall)), 2) if tick_wall else None,
            ),
            wall_seconds=round(time.perf_counter() - wall0, 1),
            truth_forwarded_to_estimator=False,
            provisional_notes=[
                PROVISIONAL_PARAMETER_NOTE,
                PROVISIONAL_NOTE,
                'Yaw is NOT estimated from vision; headings fed to the controller are a constant 0 (documented gap).',
                'Firmware failsafe on RC loss is an assumption; Pluto behaviour is UNVERIFIED.',
            ],
        )
        self._telemetry = telemetry
        self._images = images
        self._wave_log = wave_log
        self._zlog = zlog
        self._gtlog = gtlog
        if cfg.out_dir:
            self.save(cfg.out_dir)
        return self.report

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def _had_fault_land(sup):
        return any(f.severity in ('LAND', 'DISARM') and not f.detail.startswith('MISSION_COMPLETE') for f in sup.faults)

    @staticmethod
    def _takeoff_profile(tau, zf, vmax, amax=0.4):
        """Trapezoidal velocity profile: (z, vz, az) after tau seconds; ends at zf at rest."""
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

    @staticmethod
    def _feed_planner(planner, s):
        planner.update(
            DroneState(s.drone_id, s.position, s.velocity, s.raw.control_time, float(max(s.pos_sigma)), s.status)
        )

    def _apply_fault_hooks(self, rel, bodies, ids):
        for f in self.faults:
            if f.get('_done'):
                continue
            k = f['kind']
            if k == 'camera_blackout':
                self.sensor.timing.burst_dropout = tuple(
                    set(self.sensor.timing.burst_dropout) | {(START_T + f['t0'], START_T + f['t1'])}
                )
                f['_done'] = True
            elif k == 'depth_bias':
                if f['t0'] <= rel < f['t1']:
                    self.sensor.noise.systematic_bias_m = f['bias_m']
                else:
                    self.sensor.noise.systematic_bias_m = self._base_noise['systematic_bias_m']
            elif k == 'rc_blackout':
                tgt = ids if f.get('drone') in (None, 'all') else [f['drone']]
                for d in tgt:
                    L = bodies[d].link
                    bodies[d].link = LinkModel(
                        L.delay_s, L.jitter_s, L.loss_prob, tuple(L.blackout) + ((f['t0'], f['t1']),), L.seed
                    )  # plant clock starts at 0 (not START_T)
                f['_done'] = True
            elif k == 'motor_degrade' and rel >= f['t0']:
                ts = list(bodies[f['drone']].mismatch.thrust_scale)
                ts[f.get('motor', 0)] = f['scale']
                mm = bodies[f['drone']].mismatch
                bodies[f['drone']].mismatch = PlantMismatch(**{**asdict(mm), 'thrust_scale': tuple(ts)})
                f['_done'] = True
            elif k == 'wind' and rel >= f['t0']:
                for b in bodies.values():
                    mm = b.mismatch
                    b.mismatch = PlantMismatch(
                        **{**asdict(mm), 'wind_mps': tuple(f['wind']), 'gust_sd_mps': f.get('gust_sd', 0.0)}
                    )
                f['_done'] = True
            elif k == 'tilt_kick' and rel >= f['t0']:
                bodies[f['drone']].angles[0] += f['angle_rad']
                f['_done'] = True
            elif k == 'identity_swap' and rel >= f.get('t0', -1.0) and not f.get('_done'):
                a, b = f['a'], f['b']
                self.marker_of[a], self.marker_of[b] = self.marker_of[b], self.marker_of[a]
                f['_done'] = True

    def _wave_sync(self, wave_log, zlog, gtlog, gstop):
        """Phase-sync metric (evaluation only, uses TRUE altitude).

        For each wave segment and drone: delta_i = argmin RMS( z_true(t) - z_nominal(g(t) - delta) ), where
        g(t) is the planner's global wave clock and z_nominal the offset-free global wave. A common delta is
        residual actuation lag; the spread of delta_i across drones is the phase-synchronisation error.
        rmse_at_zero_lag is the plain tracking error against the global wave.
        """
        shifts = np.arange(-0.60, 0.60, 0.005)
        segs = {}
        for (seg, d), log in wave_log.items():
            zl = zlog.get((seg, d), [])
            gt = gtlog.get(seg, [])
            if len(log) < 150 or len(zl) < 150:
                continue
            gg = np.array([x[0] for x in log])
            zn = np.array([x[1] for x in log])
            tt = np.array([x[0] for x in zl])
            zt = np.array([x[1] for x in zl])
            tg = np.array([x[0] for x in gt])
            gv = np.array([x[1] for x in gt])
            g_of_t = np.interp(tt, tg, gv)
            keep = (g_of_t > g_of_t[0] + max(3.0, self.pcfg.wave_ramp_s + 0.5)) & (g_of_t < gstop.get(seg, 1e9))
            if keep.sum() < 60:
                continue
            g_of_t = g_of_t[keep]
            zt = zt[keep]
            best = (1e9, 0.0)
            e0 = None
            for sh in shifts:
                q = g_of_t - sh
                ok = (q >= gg[0]) & (q <= gg[-1])
                if ok.sum() < 40:
                    continue
                e = float(np.sqrt(np.mean((zt[ok] - np.interp(q[ok], gg, zn)) ** 2)))
                if abs(sh) < 1e-9:
                    e0 = e
                if e < best[0]:
                    best = (e, float(sh))
            segs.setdefault(str(seg), {})[d] = dict(
                lag_s=round(best[1], 3),
                rmse_best_m=round(best[0], 4),
                rmse_at_zero_lag_m=None if e0 is None else round(e0, 4),
            )
        if not segs:
            return {'note': 'no WAVE data (mission did not reach WAVE)'}
        out = {}
        for seg, per in segs.items():
            lags = np.array([v['lag_s'] for v in per.values()])
            out[seg] = dict(
                per_drone=per,
                lag_median_s=round(float(np.median(lags)), 3),
                lag_spread_s=round(float(lags.max() - lags.min()), 3),
                rmse_at_zero_lag_mean_m=round(float(np.mean([v['rmse_at_zero_lag_m'] or 0 for v in per.values()])), 4),
            )
        return out

    def save(self, out):
        out = Path(out)
        out.mkdir(parents=True, exist_ok=True)
        tag = f'n{self.cfg.n}_seed{self.cfg.seed}'
        (out / f'mission_{tag}.json').write_text(
            json.dumps(self.report, indent=2, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
        )
        import csv

        with (out / f'telemetry_{tag}.csv').open('w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(
                [
                    't_s',
                    'phase',
                    'drone',
                    'true_x',
                    'true_y',
                    'true_z',
                    'est_x',
                    'est_y',
                    'est_z',
                    'rc_throttle',
                    'supervisor_mode',
                ]
            )
            w.writerows(self._telemetry)
        if self.cfg.save_images:
            for k, v in self._images.items():
                if v is not None:
                    cv2.imwrite(str(out / f'{tag}_{k}.png'), v)
