"""Gazebo (gz sim Harmonic) window for the v4 simulation. Render-only: it never feeds anything back.

WHAT THIS FILE DOES:
  Shows the running simulation in Gazebo: every Pluto drone (model://pluto_1_2) at its true pose, the arena, the
  world origin under the camera centre, the overhead camera, and per drone the same overlay as the PyBullet window:
      bright line = where the drone ACTUALLY went
      dark line   = the DESIRED path (setpoints the controller was told to track)
      dark ball   = the desired position right now
  The physics stays in v4_plant_node (the validated 6-DoF plant with link model and fault injection); Gazebo only
  draws it, exactly like PyBullet does. Gazebo's own physics is switched off (zero gravity, static models).

HOW IT WORKS:
  1. build_world_sdf() writes a world file: ground, arena outline, origin axes, camera, one static copy of the drone
     model per drone and one small ball model per drone (the target ball). Plain text, so it is unit tested anywhere.
  2. GazeboViewer starts `gz sim` on that world in its own process group, rendering on the GPU when it can (see
     gazebo_render_backend.py), and every frame moves all drones AND target balls in one /world/<name>/set_pose_vector
     request. Nothing else is on this path, so the poses keep their rate however busy the window is.
  3. The trails are handed to WindowOverlay (gazebo_window.py), whose helper PROCESS draws them and aims the window's
     camera once. (A thread would not do: gz's Python binding holds the GIL while a request waits.)
  4. If Gazebo dies while starting (the GPU driver does that occasionally), it is started again on the next renderer
     in line, ending with the CPU. close() stops the whole Gazebo process group (server and window).
"""
from __future__ import annotations

import math
import os
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass

import numpy as np

from ..planner.models import PlannerConfig
from ..viz.palette import darker, drone_color
from ..viz.trails import TrailBuffer
from .gazebo_render_backend import RenderBackend, choose_render_backends
from .gazebo_window import DroneTrails, WindowOverlay
from .pluto_dynamics import quat_to_R

WORLD_NAME = 'swarm'
DRONE_MODEL_URI = 'model://pluto_1_2'
# Target balls are models named TARGET_PREFIX + drone id. Until a target exists a ball is parked below the ground.
TARGET_PREFIX = 'target_'
TARGET_BALL_RADIUS_M = 0.035
TARGET_PARK_Z_M = -10.0
# Trails are handed to the window thread this often (seconds). Drone poses go out every frame.
TRAIL_PERIOD_S = 0.25
POSE_TIMEOUT_MS = 200
# If Gazebo exits within this long after starting, and left a crash report, it is started again (seconds).
STARTUP_GRACE_S = 25.0
CRASH_MARKER = 'Stack trace (most recent call last)'
# Scene sizes (metres).
OUTLINE_WIDTH_M = 0.03
AXIS_LENGTH_M = 0.5
AXIS_THICKNESS_M = 0.025
CAMERA_BODY_M = (0.18, 0.12, 0.08)
CAMERA_DROP_LINE_M = 0.008


@dataclass(frozen=True)
class GazeboScene:
    """What the Gazebo world shows besides the drones. Defaults match PlannerConfig and the launch file."""
    x_min: float = PlannerConfig.x_min
    x_max: float = PlannerConfig.x_max
    y_min: float = PlannerConfig.y_min
    y_max: float = PlannerConfig.y_max
    boundary_margin: float = PlannerConfig.boundary_margin
    camera_height_m: float = 5.01
    # 2026-12-05 (tag scale): the real geofence and camera view, drawn as static wireframes (no per-frame cost).
    # fence_x / fence_y: x/y flight limits (None = the arena minus boundary_margin, the old drawing); ceiling_m: fence top
    fence_x: float | None = None
    fence_y: float | None = None
    ceiling_m: float = 0.0
    camera_hfov_deg: float = 0.0           # > 0: draw the camera's view frustum down to view_z_m
    camera_aspect: float = 0.75            # image height / width
    view_z_m: float = 1.2                  # height of the drawn view footprint (top of the wave)


def scene_from_params(p: dict, camera_height_m: float, hfov_deg: float = 100.0, aspect: float = 0.75) -> 'GazeboScene':
    """GazeboScene of a params dict: taped arena, geofence (x/y limits + ceiling), camera and its view at the wave top."""
    from swarm_v4.params import arena_box, geofence_half
    box = arena_box(p)
    fx, fy = geofence_half(p)
    ax, ay = (box[0], box[1]) if box else (fx, fy)
    ceiling = (box[2] - 0.20) if box else 2.0          # supervisor's flight ceiling (arena max height - 0.20 m)
    top = float((p.get('flight') or {}).get('hover_height_m', 1.0)) + float((p.get('wave') or {}).get('amplitude_m', 0.2))
    return GazeboScene(x_min=-ax, x_max=ax, y_min=-ay, y_max=ay, boundary_margin=0.0, camera_height_m=camera_height_m,
                       fence_x=fx, fence_y=fy, ceiling_m=ceiling, camera_hfov_deg=hfov_deg, camera_aspect=aspect,
                       view_z_m=top)


# ----------------------------------------------------------------------------------------------
# World file (pure text, no Gazebo import)
# ----------------------------------------------------------------------------------------------
def _rgba(color, alpha=1.0) -> str:
    return ' '.join(f'{c:.3f}' for c in (*color, alpha))


def _material(color, emissive=False) -> str:
    glow = f'<emissive>{_rgba(color)}</emissive>' if emissive else ''
    return f'<material><ambient>{_rgba(color)}</ambient><diffuse>{_rgba(color)}</diffuse>{glow}</material>'


def _box_visual(name, center, size, color, emissive=False) -> str:
    """One box-shaped <visual>. `emissive` makes it readable regardless of lighting."""
    return (f'<visual name="{name}"><pose>{center[0]:.4f} {center[1]:.4f} {center[2]:.4f} 0 0 0</pose>'
            f'<geometry><box><size>{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}</size></box></geometry>'
            f'{_material(color, emissive)}</visual>')


def _rectangle_outline(name, x_min, x_max, y_min, y_max, width, color) -> list:
    """Four flat strips lying on the ground along the edges of a rectangle."""
    z = 0.002
    cx, cy = (x_min + x_max) / 2, (y_min + y_max) / 2
    length_x, length_y = x_max - x_min + width, y_max - y_min + width
    return [_box_visual(f'{name}_south', (cx, y_min, z), (length_x, width, 0.002), color, True),
            _box_visual(f'{name}_north', (cx, y_max, z), (length_x, width, 0.002), color, True),
            _box_visual(f'{name}_west', (x_min, cy, z), (width, length_y, 0.002), color, True),
            _box_visual(f'{name}_east', (x_max, cy, z), (width, length_y, 0.002), color, True)]


def _origin_axes() -> list:
    """Red X, green Y, blue Z at the world origin: the point on the ground under the camera centre."""
    half, thick = AXIS_LENGTH_M / 2, AXIS_THICKNESS_M
    return [_box_visual('axis_x', (half, 0, thick / 2), (AXIS_LENGTH_M, thick, thick), (0.9, 0.1, 0.1), True),
            _box_visual('axis_y', (0, half, thick / 2), (thick, AXIS_LENGTH_M, thick), (0.1, 0.8, 0.1), True),
            _box_visual('axis_z', (0, 0, half), (thick, thick, AXIS_LENGTH_M), (0.1, 0.3, 0.95), True)]


def _line_visual(name, p0, p1, width, color) -> str:
    """A thin box from p0 to p1 (any direction)."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    length = float(np.linalg.norm(d))
    c = (p0 + p1) / 2
    yaw = math.atan2(d[1], d[0])
    pitch = -math.atan2(d[2], math.hypot(d[0], d[1]))
    return (f'<visual name="{name}"><pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 {pitch:.5f} {yaw:.5f}</pose>'
            f'<geometry><box><size>{length:.4f} {width:.4f} {width:.4f}</size></box></geometry>'
            f'{_material(color, True)}</visual>')


FENCE_COLOR = (0.95, 0.45, 0.10)
VIEW_COLOR = (0.15, 0.75, 0.95)


def fence_corners(scene: 'GazeboScene'):
    fx = scene.fence_x if scene.fence_x is not None else (scene.x_max - scene.boundary_margin)
    fy = scene.fence_y if scene.fence_y is not None else (scene.y_max - scene.boundary_margin)
    return fx, fy


def view_footprint(scene: 'GazeboScene'):
    """(half x, half y) of the area the camera sees at view_z_m (pinhole, no distortion)."""
    th = math.tan(math.radians(scene.camera_hfov_deg) / 2)
    dz = max(0.0, scene.camera_height_m - scene.view_z_m)
    return dz * th, dz * th * scene.camera_aspect


def _geofence(scene: 'GazeboScene') -> list:
    """Geofence wireframe: outline on the floor, four corner posts and the outline at the ceiling."""
    fx, fy = fence_corners(scene)
    same = abs(fx - scene.x_max) < 0.01 and abs(fy - scene.y_max) < 0.01      # fence = taped arena: one floor line
    out = [] if same else _rectangle_outline('fence_floor', -fx, fx, -fy, fy, OUTLINE_WIDTH_M, FENCE_COLOR)
    if scene.ceiling_m > 0:
        z = scene.ceiling_m
        corners = [(-fx, -fy), (fx, -fy), (fx, fy), (-fx, fy)]
        for i, (x, y) in enumerate(corners):
            out.append(_line_visual(f'fence_post_{i}', (x, y, 0), (x, y, z), 0.02, FENCE_COLOR))
            x2, y2 = corners[(i + 1) % 4]
            out.append(_line_visual(f'fence_top_{i}', (x, y, z), (x2, y2, z), 0.015, FENCE_COLOR))
    return out


def _camera_view(scene: 'GazeboScene') -> list:
    """Frustum edges from the camera to the corners of what it sees at view_z_m, and that rectangle."""
    if scene.camera_hfov_deg <= 0:
        return []
    vx, vy = view_footprint(scene)
    z, h = scene.view_z_m, scene.camera_height_m
    corners = [(-vx, -vy), (vx, -vy), (vx, vy), (-vx, vy)]
    out = []
    for i, (x, y) in enumerate(corners):
        out.append(_line_visual(f'view_ray_{i}', (0, 0, h), (x, y, z), 0.008, VIEW_COLOR))
        x2, y2 = corners[(i + 1) % 4]
        out.append(_line_visual(f'view_edge_{i}', (x, y, z), (x2, y2, z), 0.010, VIEW_COLOR))
    return out


def scene_visuals(scene: 'GazeboScene') -> list:
    """Every static visual of the scene (also used by the Gazebo physics world)."""
    return (_rectangle_outline('arena_edge', scene.x_min, scene.x_max, scene.y_min, scene.y_max,
                               OUTLINE_WIDTH_M, (0.95, 0.95, 0.95))
            + _geofence(scene) + _origin_axes() + _overhead_camera(scene.camera_height_m) + _camera_view(scene))


def _overhead_camera(height_m: float) -> list:
    """The overhead RGB-D camera and a thin line from it down to the origin it defines."""
    return [_box_visual('camera_body', (0, 0, height_m), CAMERA_BODY_M, (0.12, 0.12, 0.12)),
            _box_visual('camera_to_origin', (0, 0, height_m / 2),
                        (CAMERA_DROP_LINE_M, CAMERA_DROP_LINE_M, height_m), (0.55, 0.55, 0.55), True)]


def _drone_include(name: str, index: int) -> str:
    """One static drone, parked in a row until the first pose update moves it."""
    return (f'<include><uri>{DRONE_MODEL_URI}</uri><name>{name}</name><static>true</static>'
            f'<pose>{index * 0.6:.3f} -1 0.05 0 0 0</pose></include>')


def _target_ball(drone_id: str, index: int) -> str:
    """The drone's target ball: a static sphere in the darker shade of the drone's colour, parked out of sight."""
    return (f'<model name="{TARGET_PREFIX}{drone_id}"><static>true</static>'
            f'<pose>0 0 {TARGET_PARK_Z_M} 0 0 0</pose><link name="link"><visual name="ball"><geometry>'
            f'<sphere><radius>{TARGET_BALL_RADIUS_M}</radius></sphere></geometry>'
            f'{_material(darker(drone_color(index)), emissive=True)}</visual></link></model>')


def build_world_sdf(drone_ids, scene: GazeboScene = GazeboScene(), with_targets: bool = True) -> str:
    """Complete world file for the given drones. `with_targets` adds one target ball per drone."""
    visuals = scene_visuals(scene)
    drones = ''.join(_drone_include(d, k) for k, d in enumerate(drone_ids))
    targets = ''.join(_target_ball(d, k) for k, d in enumerate(drone_ids)) if with_targets else ''
    return f'''<?xml version="1.0"?>
<sdf version="1.8">
<world name="{WORLD_NAME}">
  <!-- Render-only world: physics runs in v4_plant_node, so Gazebo has no gravity and every model is static. -->
  <gravity>0 0 0</gravity>
  <physics name="render_only" type="dart"><max_step_size>0.01</max_step_size><real_time_factor>1</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.75 0.82 0.9 1</background><grid>false</grid></scene>
  <light type="directional" name="sun">
    <pose>0 0 10 0 0 0</pose><visualize>false</visualize>
    <direction>-0.3 0.3 -1</direction><diffuse>1 1 1 1</diffuse><cast_shadows>true</cast_shadows>
  </light>
  <model name="ground"><static>true</static><link name="link">
    <visual name="floor"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
      <material><ambient>0.45 0.5 0.45 1</ambient><diffuse>0.45 0.5 0.45 1</diffuse></material></visual>
  </link></model>
  <model name="arena"><static>true</static><link name="link">
    {"".join(visuals)}
  </link></model>
  {drones}
  {targets}
</world>
</sdf>
'''


# ----------------------------------------------------------------------------------------------
# The viewer
# ----------------------------------------------------------------------------------------------
def _gazebo_environment(backend: RenderBackend) -> dict:
    """Environment for `gz sim`: the renderer's variables, the drone model on the resource path, a writable HOME."""
    from .pluto_viewer import models_dir
    env = dict(os.environ)
    env.update(backend.environment)
    home = os.path.expanduser('~')
    if not os.access(home, os.W_OK):
        env['HOME'] = tempfile.gettempdir()           # Gazebo caches in HOME
    env['GZ_SIM_RESOURCE_PATH'] = models_dir() + os.pathsep + env.get('GZ_SIM_RESOURCE_PATH', '')
    return env


class GazeboViewer:
    """Gazebo window (or headless server) that mirrors the plant's drones; see the module docstring."""

    def __init__(self, ids, swarm, headless=False, show_paths=True, trail_len=150, scene: GazeboScene | None = None,
                 backends=None, popen=subprocess.Popen):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node
        self.ids = list(ids)
        self.Boolean, self.Pose_V = Boolean, Pose_V
        self.node = Node()
        self.com = np.asarray(swarm.sdf.get('com_offset', np.zeros(3)), float)
        self.show_paths = bool(show_paths)
        self.actual_trail = [TrailBuffer(max(2, int(trail_len))) for _ in self.ids]
        self.desired_trail = [TrailBuffer(max(2, int(trail_len))) for _ in self.ids]
        self.pose_service = f'/world/{WORLD_NAME}/set_pose_vector'
        self.next_trail_hand_over = 0.0
        self.log_file = os.path.join(tempfile.gettempdir(), f'pluto_gazebo_{os.getpid()}.log')
        self.overlay = WindowOverlay(self.log_file)

        self.world_file = os.path.join(tempfile.gettempdir(), f'pluto_swarm_world_{os.getpid()}.sdf')
        with open(self.world_file, 'w') as handle:
            handle.write(build_world_sdf(self.ids, scene or GazeboScene(), with_targets=self.show_paths))
        if not headless and not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
            print('[gazebo_viewer] no DISPLAY: running the Gazebo server without a window', flush=True)
            headless = True
        self.command = ['gz', 'sim', '-r', '-v', '2', self.world_file]
        if headless:
            self.command.insert(2, '-s')
        self._popen = popen
        self.backends = list(backends) if backends is not None else choose_render_backends()
        self.backend_index = -1
        self.proc = None
        self._start_next_backend()

    # ---------------------------------------------------------------- process
    def _start_next_backend(self):
        """Start Gazebo on the next renderer in line."""
        self.backend_index += 1
        backend = self.backends[self.backend_index]
        self.log_offset = os.path.getsize(self.log_file) if os.path.exists(self.log_file) else 0
        with open(self.log_file, 'a') as log:
            # own process group: `gz sim` starts the server and the window as children, close() stops them all
            self.proc = self._popen(self.command, env=_gazebo_environment(backend), stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
        self.started_at = time.monotonic()
        print(f'[gazebo_viewer] rendering on {backend.name} (log: {self.log_file})', flush=True)

    def _crashed_while_starting(self) -> bool:
        """True if Gazebo is gone, left a crash report, and had only just started (a window the user closed does not)."""
        if time.monotonic() - self.started_at > STARTUP_GRACE_S:
            return False
        try:
            with open(self.log_file, errors='replace') as handle:
                handle.seek(self.log_offset)
                return CRASH_MARKER in handle.read()
        except OSError:
            return False

    def connected(self):
        """False once Gazebo has exited for good (for example the window was closed)."""
        if self.proc.poll() is None:
            return True
        has_next = self.backend_index + 1 < len(self.backends)
        if has_next and self._crashed_while_starting():
            print(f'[gazebo_viewer] Gazebo crashed while starting on {self.backends[self.backend_index].name}; '
                  f'trying {self.backends[self.backend_index + 1].name}', flush=True)
            self._start_next_backend()
            self.overlay.reset()
            return True
        return False

    # ---------------------------------------------------------------- per frame
    @staticmethod
    def _add_pose(request, name, position, quaternion):
        pose = request.pose.add()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = map(float, position)
        w, x, y, z = (float(v) for v in quaternion)
        pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z = w, x, y, z

    def _send_poses(self, positions, quaternions, targets):
        """Drones and target balls in ONE request. `targets` rows that are not finite leave that ball where it is."""
        request = self.Pose_V()
        rotations = quat_to_R(quaternions)
        for k, drone in enumerate(self.ids):
            origin = positions[k] - rotations[k] @ self.com          # model origin, not centre of mass
            self._add_pose(request, drone, origin, quaternions[k])
        if targets is not None:
            for k, drone in enumerate(self.ids):
                if np.all(np.isfinite(targets[k])):
                    self._add_pose(request, f'{TARGET_PREFIX}{drone}', targets[k], (1.0, 0.0, 0.0, 0.0))
        self.node.request(self.pose_service, request, self.Pose_V, self.Boolean, POSE_TIMEOUT_MS)

    def _trail_snapshot(self):
        """Every drone's trails as plain tuples, safe to hand to the window thread."""
        return tuple(DroneTrails(drone_color(k), darker(drone_color(k)),
                                 tuple(tuple(point) for point in self.actual_trail[k].points),
                                 tuple(tuple(point) for point in self.desired_trail[k].points))
                     for k in range(len(self.ids)))

    def update(self, p, q, om, dt, desired=None):
        """Called by the viewer process with the newest plant state. `om` (rotor speeds) is not drawn."""
        p, q = np.asarray(p, float), np.asarray(q, float)
        targets = np.asarray(desired, float) if (self.show_paths and desired is not None) else None
        self._send_poses(p, q, targets)
        if self.show_paths:
            for k in range(len(self.ids)):
                self.actual_trail[k].track(p[k])
                if targets is not None and np.all(np.isfinite(targets[k])):
                    self.desired_trail[k].track(targets[k])
        now = time.monotonic()
        if self.show_paths and now >= self.next_trail_hand_over:
            self.next_trail_hand_over = now + TRAIL_PERIOD_S
            self.overlay.submit(self._trail_snapshot())

    def close(self):
        """Stop Gazebo (server and window) and remove the generated world file."""
        self.overlay.close()
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            os.remove(self.world_file)
        except OSError:
            pass
