"""Gazebo window (gazebo_viewer.py, gazebo_window.py): world file, camera aim, start-up retry, live round trip."""
import math
import os
import shutil
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from swarm_v4.nodes.gazebo_render_backend import RenderBackend
from swarm_v4.nodes.gazebo_viewer import (CRASH_MARKER, STARTUP_GRACE_S, TARGET_PARK_Z_M, TARGET_PREFIX,
                                          GazeboScene, build_world_sdf)
from swarm_v4.nodes.gazebo_window import look_at_quaternion
from swarm_v4.planner.models import PlannerConfig


def visual_names(root):
    return {v.get('name') for v in root.iter('visual')}


def test_every_drone_has_a_target_ball_parked_below_the_ground():
    ids = ['D1', 'D2', 'D3']
    root = ET.fromstring(build_world_sdf(ids))
    balls = {m.get('name'): m for m in root.findall('./world/model') if m.get('name').startswith(TARGET_PREFIX)}
    assert set(balls) == {f'{TARGET_PREFIX}{d}' for d in ids}
    for ball in balls.values():
        assert ball.findtext('static') == 'true'
        assert float(ball.findtext('pose').split()[2]) == TARGET_PARK_Z_M      # hidden until a target exists
        assert ball.find('.//sphere') is not None
    colours = {name: ball.findtext('.//ambient') for name, ball in balls.items()}
    assert len(set(colours.values())) == len(ids)                              # one colour per drone


def test_no_target_balls_when_paths_are_off():
    root = ET.fromstring(build_world_sdf(['D1', 'D2'], with_targets=False))
    assert not [m for m in root.findall('./world/model') if m.get('name').startswith(TARGET_PREFIX)]


def test_world_has_every_drone_the_arena_the_origin_and_the_camera():
    ids = ['D1', 'D2', 'D3']
    root = ET.fromstring(build_world_sdf(ids, GazeboScene(camera_height_m=4.2)))
    includes = root.findall('./world/include')
    assert [inc.findtext('name') for inc in includes] == ids
    assert all(inc.findtext('static') == 'true' for inc in includes)          # Gazebo must not simulate them
    assert root.findtext('./world/gravity').split() == ['0', '0', '0']
    names = visual_names(root)
    for edge in ('south', 'north', 'west', 'east'):
        # the flight limit is drawn as the geofence outline 'fence_floor_*' since 2026-12-05 (tag scale; was flight_limit_*)
        assert f'arena_edge_{edge}' in names and f'fence_floor_{edge}' in names
    assert {'axis_x', 'axis_y', 'axis_z', 'camera_body', 'camera_to_origin'} <= names
    camera = next(v for v in root.iter('visual') if v.get('name') == 'camera_body')
    assert [float(x) for x in camera.findtext('pose').split()[:3]] == [0.0, 0.0, 4.2]


def test_arena_outline_matches_the_planner_arena():
    cfg = PlannerConfig()
    root = ET.fromstring(build_world_sdf(['D1']))
    poses = {v.get('name'): [float(x) for x in v.findtext('pose').split()[:3]]
             for v in root.iter('visual') if v.find('pose') is not None}
    assert poses['arena_edge_east'][0] == pytest.approx(cfg.x_max)
    assert poses['arena_edge_south'][1] == pytest.approx(cfg.y_min)
    assert poses['fence_floor_west'][0] == pytest.approx(cfg.x_min + cfg.boundary_margin)


def rotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2 * np.cross(u, np.cross(u, v) + w * v)


@pytest.mark.parametrize('eye,target', [((-5, -6, 4.6), (0, 0, 0.7)), ((3, 0, 1), (0, 0, 1)),
                                        ((0, 4, 2), (1, -1, 0)), ((1, 1, 8), (1.2, 1.1, 0))])
def test_look_at_points_the_camera_axis_at_the_target(eye, target):
    q = look_at_quaternion(eye, target)
    assert math.isclose(sum(c * c for c in q), 1.0, rel_tol=1e-9)
    forward = rotate(q, (1, 0, 0))
    wanted = np.subtract(target, eye) / np.linalg.norm(np.subtract(target, eye))
    assert np.allclose(forward, wanted, atol=1e-9)
    assert abs(rotate(q, (0, 1, 0))[2]) < 1e-9                               # no roll: horizon stays level


# ------------------------------------------------------------------------------------- live, needs Gazebo
def gazebo_available():
    if shutil.which('gz') is None:
        return False
    try:
        import gz.msgs10       # noqa: F401
        import gz.transport13  # noqa: F401
    except ImportError:
        return False
    return True


@pytest.mark.skipif(not gazebo_available(), reason='Gazebo Harmonic (gz) and its Python bindings are not installed')
def test_gazebo_follows_the_plant_and_stops_cleanly():
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node

    from swarm_v4.nodes.gazebo_viewer import GazeboViewer
    from swarm_v4.nodes.v4_plant_node import _ViewerAdapter

    seen = {}
    listener = Node()
    listener.subscribe(Pose_V, '/world/swarm/pose/info',
                       lambda msg: seen.update({p.name: (p.position.x, p.position.y, p.position.z) for p in msg.pose}))
    viewer = GazeboViewer(['D1', 'D2'], _ViewerAdapter(2), headless=True)
    try:
        wanted = np.array([[1.25, -0.5, 0.9], [-1.0, 0.75, 0.4]])
        targets = wanted + 0.1
        quats = np.tile([1.0, 0, 0, 0], (2, 1))
        deadline = time.time() + 60
        while time.time() < deadline:
            assert viewer.connected(), f'gz sim exited, see {viewer.log_file}'
            viewer.update(wanted, quats, np.zeros((2, 4)), 1 / 30, desired=targets)
            drones_there = all(d in seen and np.allclose(seen[d], wanted[k], atol=1e-6)
                               for k, d in enumerate(['D1', 'D2']))
            balls_there = all(f'{TARGET_PREFIX}{d}' in seen and np.allclose(seen[f'{TARGET_PREFIX}{d}'], targets[k],
                                                                           atol=1e-6)
                              for k, d in enumerate(['D1', 'D2']))
            if drones_there and balls_there:
                break
            time.sleep(0.1)
        else:
            pytest.fail(f'Gazebo never reported the commanded drone and target-ball poses (last: {seen})')
        assert viewer.desired_trail[0].points                                   # overlay state is kept headless too
    finally:
        viewer.close()
    assert not viewer.connected()
    assert not os.path.exists(viewer.world_file)


# ------------------------------------------------------------------ start-up retry (fake process, no real Gazebo)
class FakeGazebo:
    """Stands in for the `gz sim` process. `exit_code` None = still running."""
    pid = 2 ** 22 + 7                      # above Linux's largest pid: signalling it can never hit a real process

    def __init__(self, exit_code):
        self.exit_code = exit_code
        self.returncode = exit_code

    def poll(self):
        return self.exit_code

    def wait(self, timeout=None):
        return self.exit_code


def fake_launcher(outcomes):
    """A Popen replacement that returns the given outcomes in order; ('crash', code) also writes a crash report."""
    calls = []

    def launch(command, env=None, stdout=None, stderr=None, start_new_session=None):
        kind, code = outcomes[len(calls)]
        if kind == 'crash':
            stdout.write(f'{CRASH_MARKER}:\n#0 libd3d12core.so\n')
            stdout.flush()
        calls.append(env)
        return FakeGazebo(code)
    launch.calls = calls
    return launch


GPU = RenderBackend('GPU', {'GALLIUM_DRIVER': 'd3d12'})
CPU = RenderBackend('CPU', {'LIBGL_ALWAYS_SOFTWARE': '1'})


def make_viewer_with(outcomes, backends):
    from swarm_v4.nodes.gazebo_viewer import GazeboViewer
    from swarm_v4.nodes.v4_plant_node import _ViewerAdapter
    launcher = fake_launcher(outcomes)
    return GazeboViewer(['D1'], _ViewerAdapter(1), headless=True, backends=backends, popen=launcher), launcher


def discard(viewer):
    """Stop what the viewer started without signalling the fake process group."""
    viewer.overlay.close()
    try:
        os.remove(viewer.world_file)
    except OSError:
        pass
    try:
        os.remove(viewer.log_file)
    except OSError:
        pass


needs_bindings = pytest.mark.skipif(not gazebo_available(), reason='Gazebo Python bindings are not installed')


@needs_bindings
def test_a_crash_while_starting_is_retried_on_the_next_renderer():
    viewer, launcher = make_viewer_with([('crash', -11), ('crash', -6), ('run', None)], [GPU, GPU, CPU])
    try:
        assert viewer.connected() is True                       # GPU crashed: second GPU attempt started
        assert viewer.backend_index == 1 and len(launcher.calls) == 2
        assert viewer.connected() is True                       # that crashed too: CPU started, and is running
        assert viewer.backend_index == 2 and len(launcher.calls) == 3
        assert launcher.calls[0]['GALLIUM_DRIVER'] == 'd3d12'
        assert launcher.calls[2]['LIBGL_ALWAYS_SOFTWARE'] == '1' and 'GALLIUM_DRIVER' not in launcher.calls[2]
        assert viewer.connected() is True and len(launcher.calls) == 3      # nothing more is started
    finally:
        discard(viewer)


@needs_bindings
def test_no_retry_when_every_renderer_has_crashed():
    viewer, launcher = make_viewer_with([('crash', -11), ('crash', -11)], [GPU, CPU])
    try:
        assert viewer.connected() is True
        assert viewer.connected() is False                      # nothing left to try
        assert len(launcher.calls) == 2
    finally:
        discard(viewer)


@needs_bindings
def test_a_window_the_user_closed_is_not_restarted():
    viewer, launcher = make_viewer_with([('quit', 0)], [GPU, CPU])
    try:
        assert viewer.connected() is False                      # exited normally, no crash report
        assert len(launcher.calls) == 1
    finally:
        discard(viewer)


@needs_bindings
def test_a_crash_long_after_starting_is_not_retried():
    viewer, launcher = make_viewer_with([('crash', -11)], [GPU, CPU])
    try:
        viewer.started_at -= STARTUP_GRACE_S + 1                # it ran for a while before dying
        assert viewer.connected() is False
        assert len(launcher.calls) == 1
    finally:
        discard(viewer)
