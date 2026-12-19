"""Render-only 3-D windows for the simulation. They never feed anything back into control.

  pybullet : PyBullet GUI, base_link.dae + 4 spinning rotor_N.dae from the supplied SDF (this file).
  gazebo   : gz sim (Harmonic) window with the same drones, trails and target balls (gazebo_viewer.py).

Both run in their own process (ProcessViewer), so closing the window never stops the simulation.
"""
import os
import queue

import numpy as np

from .pluto_dynamics import quat_to_R
from ..viz.palette import PALETTE as _PALETTE, drone_color, darker
from ..viz.trails import TrailBuffer


def models_dir():
    from .pluto_dynamics import find_model_sdf
    sdf = find_model_sdf()
    if sdf is None:
        raise FileNotFoundError('pluto_1_2/model.sdf not found')
    return os.path.dirname(os.path.dirname(sdf))          # .../models


def make_viewer(kind, ids, swarm, show_paths=True, trail_len=150, scene=None):
    """kind: pybullet | pybullet-direct (headless, for tests) | gazebo | gazebo-direct (server only, no window).
    show_paths / trail_len: desired + actual trails and target balls (both viewers).
    scene: gazebo_viewer.GazeboScene (arena and camera drawn by Gazebo); None = defaults."""
    kind = {'bullet': 'pybullet', 'true': 'pybullet', 'gz': 'gazebo', 'gz-direct': 'gazebo-direct'}.get(kind, kind)
    if kind not in ('pybullet', 'pybullet-direct', 'gazebo', 'gazebo-direct'):
        raise ValueError(f'unknown viewer {kind!r} (use none|pybullet|gazebo|gazebo-direct)')
    return ProcessViewer(kind, ids, swarm, show_paths=show_paths, trail_len=trail_len, scene=scene)


def _viewer_main(kind, ids, swarm_state, show_paths, trail_len, fps, q, stop, scene=None):
    """Body of the viewer PROCESS: build the GUI here and draw the newest state handed over by the plant."""
    import time
    import traceback
    from types import SimpleNamespace
    swarm = SimpleNamespace(**swarm_state)
    try:
        if kind in ('gazebo', 'gazebo-direct'):
            from .gazebo_viewer import GazeboViewer
            inner = GazeboViewer(ids, swarm, headless=(kind == 'gazebo-direct'), show_paths=show_paths,
                                 trail_len=trail_len, scene=scene)
        else:
            inner = PyBulletViewer(ids, swarm, direct=(kind == 'pybullet-direct'),
                                   show_paths=show_paths, trail_len=trail_len, scene=scene)
    except Exception as e:                    # noqa: BLE001  (cosmetic: the simulation runs without a window)
        print(f'[pluto_viewer] disabled: {e}', flush=True)
        return
    last, errors = time.perf_counter(), 0
    try:
        while not stop.is_set():
            if not inner.connected():
                print('[pluto_viewer] window closed; the simulation keeps running', flush=True)
                break
            try:
                st = q.get(timeout=0.5)
            except queue.Empty:
                continue
            t0 = time.perf_counter()
            try:
                inner.update(st[0], st[1], st[2], t0 - last, st[3])
            except Exception:                 # noqa: BLE001
                errors += 1
                if errors == 1:               # report the first drawing error instead of failing silently
                    print('[pluto_viewer] drawing error (later ones are only counted):\n' + traceback.format_exc(),
                          flush=True)
            last = t0
            time.sleep(max(0.0, 1.0 / fps - (time.perf_counter() - t0)))
    finally:
        inner.close()


class ProcessViewer:
    """Runs the 3-D viewer in its own PROCESS (it used to be a thread inside the physics node).

      * Closing the window or losing the display (Xlib: "X connection to :0 broken") used to call exit() inside the
        plant and stop the whole simulation. Now only the viewer process ends; physics, sensors and the mission go on.
      * A slow GUI can never stall physics: the plant hands over at most the newest frame and never waits.
    """

    def __init__(self, kind, ids, swarm, show_paths=True, trail_len=150, fps=30.0, scene=None):
        import multiprocessing as mp
        ctx = mp.get_context('spawn')
        self._q = ctx.Queue(maxsize=1)
        self._stop = ctx.Event()
        state = {'sdf': dict(swarm.sdf), 's': np.asarray(swarm.s, float)}
        self._proc = ctx.Process(target=_viewer_main, name='pluto-viewer', daemon=True,
                                 args=(kind, list(ids), state, bool(show_paths), int(trail_len), float(fps),
                                       self._q, self._stop, scene))
        self._proc.start()
        self.dropped = 0
        self._closed_reported = False

    @property
    def alive(self):
        return self._proc.is_alive()

    def update(self, p, q, om, dt, desired=None):
        """desired: (n,3) positions the controller is currently told to fly to (NaN rows = none yet)."""
        if not self._proc.is_alive():
            if not self._closed_reported:
                self._closed_reported = True
                print(f'[pluto_viewer] 3-D window process ended (exit code {self._proc.exitcode}); '
                      f'the simulation keeps running', flush=True)
            return
        item = (np.array(p, float), np.array(q, float), np.array(om, float),
                None if desired is None else np.array(desired, float))
        try:
            self._q.put_nowait(item)
        except queue.Full:                    # viewer busy: replace the stale frame with the newest one
            try:
                self._q.get_nowait()
            except queue.Empty:
                pass
            try:
                self._q.put_nowait(item)
            except queue.Full:
                self.dropped += 1

    def stats(self):
        return {'viewer_alive': self._proc.is_alive(), 'viewer_exitcode': self._proc.exitcode,
                'viewer_frames_dropped': self.dropped}

    def close(self):
        self._stop.set()
        self._proc.join(timeout=2.0)
        if self._proc.is_alive():
            self._proc.terminate()
            self._proc.join(timeout=1.0)


class PyBulletViewer:
    """PyBullet window. Besides the drone bodies it can draw, per drone:
         bright line  = where the drone ACTUALLY went (true position)
         dark line    = the DESIRED path (the setpoints the controller was told to track)
         dark ball    = the desired position right now (the target the drone is chasing)
    """

    def __init__(self, ids, swarm, direct=False, show_paths=True, trail_len=150, scene=None):
        import pybullet as pb
        import pybullet_data
        self.pb = pb
        self.ids = ids
        self.sw = swarm
        self.show_paths = bool(show_paths)
        self.trail_len = max(2, int(trail_len))
        self.cid = pb.connect(pb.DIRECT if direct else pb.GUI)
        pb.setAdditionalSearchPath(pybullet_data.getDataPath())
        pb.loadURDF('plane.urdf')
        reach = 3.8 if scene is None else max(3.8, 1.7 * max(scene.x_max, scene.y_max))
        pb.resetDebugVisualizerCamera(reach, 45, -32, [0, 0, 0.85])
        if scene is not None:
            self._draw_scene(scene)
        mesh_dir = os.path.join(models_dir(), 'pluto_1_2', 'meshes')
        from .pluto_dynamics import find_model_sdf
        import xml.etree.ElementTree as ET
        root = ET.parse(find_model_sdf()).getroot()
        pose = {}
        for ln in root.iter('link'):
            pose[ln.get('name')] = [float(x) for x in ln.findtext('pose', '0 0 0 0 0 0').split()][:3]
        self.com = np.asarray(swarm.sdf.get('com_offset', np.zeros(3)), float)
        base_vis = pb.createVisualShape(pb.GEOM_MESH, fileName=os.path.join(mesh_dir, 'base_link.dae'))
        rot_vis = [pb.createVisualShape(pb.GEOM_MESH, fileName=os.path.join(mesh_dir, f'rotor_{i}.dae'))
                   for i in range(4)]
        self.bodies = []
        for k, d in enumerate(ids):
            body = pb.createMultiBody(
                baseMass=0, baseVisualShapeIndex=base_vis, basePosition=[0, 0, 0],
                linkMasses=[0] * 4, linkCollisionShapeIndices=[-1] * 4,
                linkVisualShapeIndices=rot_vis,
                linkPositions=[pose[f'rotor_{i}'] for i in range(4)],
                linkOrientations=[[0, 0, 0, 1]] * 4, linkInertialFramePositions=[[0, 0, 0]] * 4,
                linkInertialFrameOrientations=[[0, 0, 0, 1]] * 4, linkParentIndices=[0] * 4,
                linkJointTypes=[pb.JOINT_REVOLUTE] * 4, linkJointAxis=[[0, 0, 1]] * 4)
            self.bodies.append(body)
        self.angle = np.zeros((len(ids), 4))
        # slow-motion factor for rotor visual spin so it is visible at 30 fps
        self.spin_visual_scale = 0.02
        self.actual_trail = [TrailBuffer(self.trail_len) for _ in ids]
        self.desired_trail = [TrailBuffer(self.trail_len) for _ in ids]
        self.target_ball = []
        if self.show_paths:
            for k in range(len(ids)):
                vis = pb.createVisualShape(pb.GEOM_SPHERE, radius=0.035, rgbaColor=[*darker(drone_color(k)), 1.0])
                self.target_ball.append(pb.createMultiBody(baseMass=0, baseVisualShapeIndex=vis,
                                                           basePosition=[0, 0, -10]))   # parked until a target exists

    def _draw_scene(self, scene):
        """Static lines, drawn once (no per-frame cost): taped arena (white), geofence box (orange: floor, posts,
        ceiling), overhead camera (dark) with its view frustum and what it sees at the wave top (blue)."""
        from .gazebo_viewer import fence_corners, view_footprint, FENCE_COLOR, VIEW_COLOR
        pb = self.pb
        def rect(x, y, z, color, width):
            c = [(-x, -y), (x, -y), (x, y), (-x, y)]
            for i in range(4):
                pb.addUserDebugLine([*c[i], z], [*c[(i + 1) % 4], z], list(color), lineWidth=width)
        rect(scene.x_max, scene.y_max, 0.003, (0.95, 0.95, 0.95), 2.0)
        fx, fy = fence_corners(scene)
        if abs(fx - scene.x_max) > 0.01 or abs(fy - scene.y_max) > 0.01:
            rect(fx, fy, 0.004, FENCE_COLOR, 2.0)
        if scene.ceiling_m > 0:
            rect(fx, fy, scene.ceiling_m, FENCE_COLOR, 1.5)
            for x, y in [(-fx, -fy), (fx, -fy), (fx, fy), (-fx, fy)]:
                pb.addUserDebugLine([x, y, 0], [x, y, scene.ceiling_m], list(FENCE_COLOR), lineWidth=1.5)
        h = scene.camera_height_m
        cam = pb.createVisualShape(pb.GEOM_BOX, halfExtents=[0.09, 0.06, 0.04], rgbaColor=[0.12, 0.12, 0.12, 1])
        pb.createMultiBody(baseMass=0, baseVisualShapeIndex=cam, basePosition=[0, 0, h])
        if scene.camera_hfov_deg > 0:
            vx, vy = view_footprint(scene)
            rect(vx, vy, scene.view_z_m, VIEW_COLOR, 1.0)
            for x, y in [(-vx, -vy), (vx, -vy), (vx, vy), (-vx, vy)]:
                pb.addUserDebugLine([0, 0, h], [x, y, scene.view_z_m], list(VIEW_COLOR), lineWidth=1.0)

    def connected(self):
        """False once the user closed the PyBullet window."""
        try:
            return bool(self.pb.isConnected(self.cid))
        except Exception:                     # noqa: BLE001
            return False

    def _extend_trail(self, trail, point, color, width):
        """Draw the new segment (if the point moved enough) and delete the segment that fell off the far end."""
        seg = trail.step(point)
        if seg is None:
            return
        item = self.pb.addUserDebugLine(seg[0].tolist(), seg[1].tolist(), list(color), lineWidth=width)
        old = trail.push_item(item)
        if old is not None:
            self.pb.removeUserDebugItem(old)

    def _draw_paths(self, p, desired):
        for k in range(len(self.ids)):
            col = drone_color(k)
            self._extend_trail(self.actual_trail[k], p[k], col, 3.0)
            if desired is not None and np.all(np.isfinite(desired[k])):
                self.pb.resetBasePositionAndOrientation(self.target_ball[k], desired[k].tolist(), [0, 0, 0, 1])
                self._extend_trail(self.desired_trail[k], desired[k], darker(col), 1.5)

    def update(self, p, q, om, dt, desired=None):
        pb = self.pb
        R = quat_to_R(q)
        self.angle += self.sw.s[None, :] * om * dt * self.spin_visual_scale
        for k, body in enumerate(self.bodies):
            origin = p[k] - R[k] @ self.com
            pb.resetBasePositionAndOrientation(body, origin.tolist(), [q[k, 1], q[k, 2], q[k, 3], q[k, 0]])
            for j in range(4):
                pb.resetJointState(body, j, float(self.angle[k, j]))
        if self.show_paths:
            self._draw_paths(p, desired)

    def close(self):
        try:
            self.pb.disconnect(self.cid)
        except Exception:
            pass
