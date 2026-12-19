"""Optional Gazebo (gz-sim 8 / Harmonic, DART) physics for the v4 simulation: launch arg physics:=gazebo (2026-12-05).

WHAT IT DOES
  The default plant (rigid_body.RigidBodyQuad) integrates every drone itself. In this mode Gazebo does the rigid-body
  physics instead: gravity, the measured Pluto model (models/pluto_1_2: 52 g base + four 0.46 g rotor links on revolute
  joints, full inertia), floor contact with friction and drone-to-drone collisions. The Gazebo server runs INSIDE the
  plant process (gz.sim8 TestFixture) and is stepped in lockstep with the plant's simulated clock, so the camera pacing,
  link model, faults, barometer, telemetry and realism effects all work unchanged.

HOW (per Gazebo step, 2 ms):
  1. GzBody (same interface as RigidBodyQuad) has already received its RC through the link model, failsafe and the
     realism RC hooks (hover bias, lean, yaw drift, throttle backlash / lag).
  2. The emulated Pluto angle-mode flight controller (nodes/pluto_dynamics.PlutoSwarm.fc_step: angle P -> rate PID ->
     X mixer) turns RC + the drone's Gazebo attitude / body rates into rotor-speed commands.
  3. Rotor speeds follow with a first-order lag; thrust kT w^2 and reaction torque per rotor give a body force + torque
     about the centre of mass, plus rotor drag (horizontal, ~ sum of rotor speeds), air drag, wind and the realism
     extra forces (downwash, wake shake, ground effect as thrust gain). One add_world_wrench on base_link per drone.
  4. DART integrates; the new pose / velocity are written back into GzBody (p, v, angles, rates, motors).
Heights: GzBody.p z = 0 when resting on the floor (COM height minus the model's ground clearance), as the default plant.
Not supported here: tilt_kick fault, mass_scale / inertia_scale mismatch (warned).
"""
import math
import os
import tempfile

import numpy as np

from .rigid_body import RigidBodyQuad, G

STEP_S = 0.002          # Gazebo step (the Pluto FC emulator was designed for 2 ms)


def models_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    cands = []
    try:
        from ament_index_python.packages import get_package_share_directory
        cands.append(os.path.join(get_package_share_directory('swarm_v4'), 'models'))
    except Exception:  # noqa: BLE001
        pass
    cands.append(os.path.abspath(os.path.join(here, '..', '..', 'models')))
    for c in cands:
        if os.path.exists(os.path.join(c, 'pluto_1_2', 'model.sdf')):
            return c
    raise FileNotFoundError('models/pluto_1_2/model.sdf not found')


def build_physics_world(names, starts, ground_clearance, step_s=STEP_S, arena_half=(1.5, 1.5), scene=None):
    """World SDF with gravity, DART, a floor with friction and one free (non-static) Pluto per drone.
    scene (gazebo_viewer.GazeboScene, optional): arena, geofence and camera view drawn as in the render-only window."""
    drones = ''.join(
        f'<include><uri>model://pluto_1_2</uri><name>{n}</name>'
        f'<pose>{float(starts[n][0]):.4f} {float(starts[n][1]):.4f} {ground_clearance + 0.002:.4f} 0 0 0</pose></include>\n'
        for n in names)
    hx, hy = arena_half
    if scene is not None:
        from swarm_v4.nodes.gazebo_viewer import scene_visuals
        edge = ''.join(scene_visuals(scene))
    else:
        edge = ''.join(
        f'<visual name="e{i}"><pose>{x} {y} 0.001 0 0 0</pose><geometry><box><size>{sx} {sy} 0.002</size></box></geometry>'
        f'<material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse></material></visual>'
        for i, (x, y, sx, sy) in enumerate([(0, hy, 2 * hx, 0.03), (0, -hy, 2 * hx, 0.03),
                                            (hx, 0, 0.03, 2 * hy), (-hx, 0, 0.03, 2 * hy)]))
    return f'''<?xml version="1.0"?>
<sdf version="1.9">
<world name="swarm_gz_physics">
  <gravity>0 0 {-G}</gravity>
  <physics name="dart_2ms" type="dart"><max_step_size>{step_s}</max_step_size><real_time_factor>0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.4 0.2 -0.9</direction></light>
  <model name="floor"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
      <surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2></ode></friction></surface></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry>
      <material><ambient>0.35 0.36 0.38 1</ambient><diffuse>0.35 0.36 0.38 1</diffuse></material></visual>
    {edge}
  </link></model>
{drones}</world>
</sdf>
'''


class GzBody(RigidBodyQuad):
    """RigidBodyQuad interface (link model, failsafe, realism hooks, touchdown tracking) whose motion comes from Gazebo.
    step(dt) only advances the clock, delivers RC and prepares the RC the flight controller sees; GazeboSwarm.step()
    then runs Gazebo and writes the new state back."""

    def __post_init__(self):
        super().__post_init__()
        self.fc_rc = np.array([1500.0, 1500.0, 1500.0, 1000.0])
        self._landed = True

    def step(self, dt):
        q = self.q
        if dt <= 0:
            raise ValueError('Positive dt required')
        self.t += dt
        self._deliver()
        if (self.armed and self.failsafe_timeout_s and self.t - self.last_delivered_t > self.failsafe_timeout_s
                and self.t > self.failsafe_timeout_s + 1.0):
            self.rc = (1500.0, 1500.0, 1500.0, q.assumed_hover_rc - 60.0)
        roll_rc, pitch_rc, yaw_rc, thr_rc = self.rc
        if self.throttle_backlash_rc > 0:
            h = 0.5 * self.throttle_backlash_rc
            if self._thr_b is None:
                self._thr_b = thr_rc
            elif thr_rc > self._thr_b + h:
                self._thr_b = thr_rc - h
            elif thr_rc < self._thr_b - h:
                self._thr_b = thr_rc + h
            thr_rc = self._thr_b
        if self.throttle_tau_s > 0:
            self._thr_f = thr_rc if self._thr_f is None else \
                self._thr_f + (1 - math.exp(-dt / self.throttle_tau_s)) * (thr_rc - self._thr_f)
            thr_rc = self._thr_f
        mm = self.mismatch
        gain = self.rc_per_mps2_gain * mm.rc_per_mps2_scale
        thr = q.assumed_hover_rc + (thr_rc - q.assumed_hover_rc - mm.hover_rc_bias - self.hover_bias_rc) / gain
        rpr = q.rc_per_rad * mm.rc_per_rad_scale
        att = np.array([(roll_rc - 1500.0) / rpr, (pitch_rc - 1500.0) / rpr]) + self.angle_bias
        if self.attitude_tau_s > 0:
            self._att_f += (1 - math.exp(-dt / self.attitude_tau_s)) * (att - self._att_f)
            att = self._att_f.copy()
        self.fc_rc = np.array([1500.0 + att[0] * q.rc_per_rad, 1500.0 + att[1] * q.rc_per_rad,
                               yaw_rc + 100.0 * self.yawrate_bias, thr])
        return None


class GazeboSwarm:
    """Owns the in-process Gazebo server and steps it for all GzBody drones (see module docstring)."""

    def __init__(self, bodies, ids, q, gui=False, rotor_drag_coef=3e-6, log=print, scene=None):
        from gz.sim8 import TestFixture, World, Model, Link, world_entity  # noqa: F401
        from gz.common5 import set_verbosity
        from swarm_v4.nodes.pluto_dynamics import PlutoSwarm, MotorParams, FcParams, load_sdf_params
        self.gz = __import__('gz.sim8', fromlist=['World'])
        self.math = __import__('gz.math7', fromlist=['Vector3d'])
        set_verbosity(1)
        self.log = log
        self.ids = list(ids)
        self.bodies = [bodies[d] for d in self.ids]
        self.n = len(self.ids)
        sdf = load_sdf_params(os.path.join(models_dir(), 'pluto_1_2', 'model.sdf'))
        self.mass = float(sdf['mass'])
        self.J = np.asarray(sdf['J'], float)
        self.ground = float(sdf['ground_clearance_m'])
        twr = 4 * q.k_thrust * q.max_motor_rad_s ** 2 / (q.mass_kg * G)
        mp = MotorParams(twr=twr, tau_motor_s=q.motor_time_constant_s, drag_lin=q.linear_drag_n_per_mps, drag_quad=0.0)
        fp = FcParams(rc_per_rad_roll=q.rc_per_rad, rc_per_rad_pitch=q.rc_per_rad, rc_per_mps2_thrust=q.rc_per_mps2,
                      hover_rc=q.assumed_hover_rc)
        self.fc = PlutoSwarm(self.n, np.zeros((self.n, 3)), sdf=sdf, motor=mp, fc=fp, seed=7)
        self.fc.om[:] = 0.0
        self.fc.om_cmd[:] = 0.0
        self.rotor_drag = float(rotor_drag_coef)
        self.linear_drag = float(q.linear_drag_n_per_mps)
        for b in self.bodies:
            if b.mismatch.mass_scale != 1.0 or b.mismatch.inertia_scale != 1.0:
                log('physics:=gazebo ignores mass_scale / inertia_scale (the Gazebo model has the measured values)')
        # ---- world + server
        os.environ['GZ_SIM_RESOURCE_PATH'] = models_dir() + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
        os.environ.setdefault('GZ_PARTITION', f'swarm_gzphys_{os.getpid()}')
        self.partition = os.environ['GZ_PARTITION']
        starts = {d: b.p.copy() for d, b in zip(self.ids, self.bodies)}
        fd, self.world_file = tempfile.mkstemp(prefix='swarm_gz_physics_', suffix='.sdf')
        with os.fdopen(fd, 'w') as fh:
            fh.write(build_physics_world(self.ids, starts, self.ground, scene=scene))
        self.fixture = TestFixture(self.world_file)
        self.links = None
        self.state_p = np.zeros((self.n, 3))
        self.state_v = np.zeros((self.n, 3))
        self.state_R = np.tile(np.eye(3), (self.n, 1, 1))
        self.state_w = np.zeros((self.n, 3))           # body rates
        self.have_state = False
        self.fixture.on_pre_update(self._pre)
        self.fixture.on_post_update(self._post)
        self.fixture.finalize()
        self.server = self.fixture.server()
        self.server.run(True, 2, False)                 # create entities, enable velocity checks
        self.server.run(True, 2, False)
        self.gui = None
        if gui:
            self.open_gui()
        log(f'Gazebo physics: DART, step {STEP_S * 1e3:.0f} ms, {self.n} free Pluto models (mass {self.mass * 1e3:.1f} g, '
            f'thrust/weight {twr:.2f}), partition {self.partition}, world {self.world_file}')

    # ------------------------------------------------------------------------------------------------ gz callbacks
    def _find_links(self, ecm):
        gz = self.gz
        world = gz.World(gz.world_entity(ecm))
        links = []
        for d in self.ids:
            m = gz.Model(world.model_by_name(ecm, d))
            ln = gz.Link(m.link_by_name(ecm, 'base_link'))
            ln.enable_velocity_checks(ecm, True)
            links.append(ln)
        self.links = links

    def _read(self, ecm):
        for i, ln in enumerate(self.links):
            pose = ln.world_inertial_pose(ecm) or ln.world_pose(ecm)
            if pose is None:
                return False
            p, r = pose.pos(), pose.rot()
            w, x, y, z = r.w(), r.x(), r.y(), r.z()
            self.state_R[i] = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
            self.state_p[i] = (p.x(), p.y(), p.z())
            lv, av = ln.world_linear_velocity(ecm), ln.world_angular_velocity(ecm)
            if lv is not None:
                self.state_v[i] = (lv.x(), lv.y(), lv.z())
            if av is not None:
                self.state_w[i] = self.state_R[i].T @ np.array([av.x(), av.y(), av.z()])
        self.have_state = True
        return True

    def _pre(self, info, ecm):
        if self.links is None:
            self._find_links(ecm)
            return
        if not self._read(ecm):
            return
        dt = STEP_S
        f = self.fc
        # feed the Gazebo state into the FC emulator, then let it compute rotor-speed commands
        for i in range(self.n):
            R = self.state_R[i]
            qw = math.sqrt(max(1e-12, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
            f.q[i] = (qw, (R[2, 1] - R[1, 2]) / (4 * qw), (R[0, 2] - R[2, 0]) / (4 * qw), (R[1, 0] - R[0, 1]) / (4 * qw))
        f.q /= np.linalg.norm(f.q, axis=1, keepdims=True)
        f.w[:] = self.state_w
        rc = np.array([b.fc_rc for b in self.bodies])
        armed = np.array([b.armed for b in self.bodies])
        f.fc_step(rc, dt)
        om_cmd = np.where(armed[:, None], f.om_cmd, 0.0)
        f.i_term[~armed] = 0.0
        ap = 1.0 - math.exp(-dt / f.mp.tau_motor_s)
        f.om += ap * (om_cmd - f.om)
        V3 = self.math.Vector3d
        for i, (b, ln) in enumerate(zip(self.bodies, self.links)):
            scale = np.asarray(b.mismatch.thrust_scale, float)
            om = np.minimum(f.om[i], f.mp.omega_max * math.sqrt(max(b.max_thrust_scale, 0.0)))
            thrust_i = f.kT * om ** 2 * scale * b.thrust_gain
            Q_i = f.kQ * om ** 2 * scale
            tau_b = np.array([(f.rpos[:, 1] * thrust_i).sum(), -(f.rpos[:, 0] * thrust_i).sum(),
                              -(f.s * Q_i).sum()])
            R = self.state_R[i]
            F_w = R @ np.array([0.0, 0.0, thrust_i.sum()])
            # rotor drag: horizontal (body x/y) air-relative velocity x sum of rotor speeds (gz MulticopterMotorModel style)
            wind = np.asarray(b.mismatch.wind_mps, float)
            v_rel = self.state_v[i] - wind
            vb = R.T @ v_rel
            F_w += R @ (-self.rotor_drag * om.sum() * np.array([vb[0], vb[1], 0.0]))
            F_w += -self.linear_drag * b.mismatch.drag_scale * v_rel
            if b.armed:
                F_w += self.mass * np.asarray(b.ext_accel, float)
                tau_b = tau_b + self.J @ np.asarray(b.ext_ang_acc, float)
            tau_w = R @ tau_b
            ln.add_world_wrench(ecm, V3(*F_w), V3(*tau_w))

    def _post(self, info, ecm):
        if self.links is not None:
            self._read(ecm)

    # ------------------------------------------------------------------------------------------------ stepping
    def step(self, dt):
        """Advance Gazebo by dt (after every GzBody.step(dt)) and write the new state back into the bodies."""
        n_iter = max(1, int(round(dt / STEP_S)))
        self.server.run(True, n_iter, False)
        f = self.fc
        for i, b in enumerate(self.bodies):
            p = self.state_p[i].copy()
            p[2] -= self.ground
            b.p = p
            b.v = self.state_v[i].copy()
            R = self.state_R[i]
            b.angles = np.array([math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
                                 math.atan2(R[1, 0], R[0, 0])])
            b.rates = self.state_w[i].copy()
            b.motors = f.om[i].copy()
            z = p[2]
            if z > 0.02:
                b._airborne = True
            on = z < 0.006
            if not on:
                b._vz_before = float(b.v[2])              # impact speed = last descent speed before contact
            if on and not b.on_ground and b._airborne:
                speed = float(max(0.0, -getattr(b, '_vz_before', b.v[2])))
                b.last_impact_speed = speed
                b.max_impact_speed = max(b.max_impact_speed, speed)
                b.impact_count += 1
                tilt = float(np.max(np.abs(b.angles[:2])))
                b.touchdown_events.append((b.t, speed, tilt))
                if speed > 1.0 or tilt > 0.6:
                    b.hard_landing = True
                b._airborne = False
            b.on_ground = on

    def open_gui(self):
        """Gazebo window = GUI client of the in-process server, rendered on the GPU when possible (same renderer choice
        and crash fallback as the render-only GazeboViewer: CPU llvmpipe ~9 fps / 2.3 cores, GPU d3d12 ~75 fps / 0.8)."""
        import subprocess
        import time
        from swarm_v4.nodes.gazebo_render_backend import choose_render_backends
        from swarm_v4.nodes.gazebo_viewer import _gazebo_environment
        for backend in choose_render_backends():
            try:
                self.gui = subprocess.Popen(['gz', 'sim', '-g', '-v', '1'], env=_gazebo_environment(backend),
                                            start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError as e:
                self.log(f'Gazebo window not started: {e}')
                return
            time.sleep(4.0)                       # the D3D12 driver occasionally dies while starting: try the next one
            if self.gui.poll() is None:
                self.log(f'Gazebo window: gz sim -g on {backend.name} (GUI client of the in-process physics server)')
                return
            self.log(f'Gazebo window crashed while starting on {backend.name}; trying the next renderer')
        self.gui = None

    def close(self):
        if self.gui is not None and self.gui.poll() is None:
            import signal
            try:
                os.killpg(self.gui.pid, signal.SIGTERM)
            except OSError:
                pass
        try:
            os.unlink(self.world_file)
        except OSError:
            pass
