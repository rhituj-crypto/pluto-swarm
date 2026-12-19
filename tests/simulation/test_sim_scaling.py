"""Scaled simulation (2026-12-05, tag scale): arena / geofence / camera height by drone count, drawn scene, planner
process."""
import math
import xml.etree.ElementTree as ET

import pytest

from swarm_v4 import params as P
from swarm_v4.nodes.gazebo_viewer import build_world_sdf, scene_from_params, view_footprint


# fov87 (2026-12-06): camera 58 deg along x x 87 deg along y; 1-4 drones fixed 3.05 m, 5-10 raised (was 3.90/4.75/5.60)
@pytest.mark.parametrize('n,side,cam', [(1, 3.0, 3.05), (4, 3.0, 3.05), (5, 4.5, 5.55), (6, 4.5, 5.55),
                                        (7, 6.0, 6.90), (8, 6.0, 6.90), (9, 7.5, 8.25), (10, 7.5, 8.25)])
def test_arena_geofence_and_camera_scale_with_drone_count(n, side, cam, monkeypatch):
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    p = P.load_params(P.sim_params_path(n))
    hx, hy = P.geofence_half(p)
    assert P.arena_box(p)[:2] == (side / 2, side / 2) and (hx, hy) == (side / 2, side / 2)
    h = P.sim_camera_height(p, n_drones=n)
    assert h == pytest.approx(cam)
    assert h >= P.SIM_CAMERA_MIN_HEIGHT_M                     # never below 10 ft
    if n <= 4:
        assert h == pytest.approx(3.05)                       # 10 ft, fixed for 1-4 drones (on request, fov87)


def test_camera_image_is_87_by_58_with_87_along_the_line_axis():
    w, h = P.sim_camera_image()
    assert (w, h) == (720, 1232)                              # width = world x (58 deg), height = world y (87 deg)
    fx = w / 2 / math.tan(math.radians(58.0) / 2)
    assert math.degrees(2 * math.atan(h / 2 / fx)) == pytest.approx(87.0, abs=0.1)


@pytest.mark.parametrize('n', [6, 8, 10])
def test_whole_geofence_in_camera_view_at_the_wave_top(n):
    p = P.load_params(P.sim_params_path(n))
    sc = scene_from_params(p, P.sim_camera_height(p, n_drones=n), P.SIM_CAMERA_FOV_X_DEG, P.sim_camera_aspect())
    vx, vy = view_footprint(sc)
    assert vx >= sc.fence_x + 0.15 - 1e-6 and vy >= sc.fence_y + 0.15 - 1e-6


def test_four_drone_camera_sees_y_fence_but_not_the_whole_x_fence():
    p = P.load_params(P.sim_params_path(4))
    sc = scene_from_params(p, P.sim_camera_height(p, n_drones=4), P.SIM_CAMERA_FOV_X_DEG, P.sim_camera_aspect())
    vx, vy = view_footprint(sc)
    assert vx == pytest.approx(1.03, abs=0.01) and vy == pytest.approx(1.76, abs=0.01)


@pytest.mark.parametrize('n', [4, 6, 10])
def test_floor_tags_inside_the_image(n):
    from swarm_v4.nodes.v4_common import sim_floor_tags
    p = P.load_params(P.sim_params_path(n))
    h = P.sim_camera_height(p, n_drones=n)
    tx = math.tan(math.radians(P.SIM_CAMERA_FOV_X_DEG) / 2)
    ty = math.tan(math.radians(P.SIM_CAMERA_FOV_Y_DEG) / 2)
    plate = 0.24 * 8 / 6 / 2                                  # floor_tag_scene plate half side
    for x, y in sim_floor_tags(h, P.SIM_CAMERA_FOV_X_DEG, P.sim_camera_aspect()):
        assert abs(x) + plate < h * tx and abs(y) + plate < h * ty


@pytest.mark.parametrize('n', [5, 9])
def test_bigger_arenas_fly_faster_to_the_slots(n):
    assert P.load_params(P.sim_params_path(n))['formation']['acquisition_speed_mps'] == pytest.approx(0.30)
    assert P.load_params(P.sim_params_path(4))['formation']['acquisition_speed_mps'] == pytest.approx(0.18)


def test_world_draws_geofence_box_camera_and_view():
    p = P.load_params(P.sim_params_path(8))
    world = ET.fromstring(build_world_sdf(['D1'], scene_from_params(p, P.sim_camera_height(p, n_drones=8))))
    names = [v.get('name') for v in world.iter('visual')]
    assert 'fence_floor_south' not in names           # fence = taped arena here: one floor outline (arena_edge)
    for want in ('arena_edge_south', 'fence_post_0', 'fence_top_3', 'camera_body', 'view_ray_2', 'view_edge_1'):
        assert want in names, want
    cam = next(v for v in world.iter('visual') if v.get('name') == 'camera_body')
    assert float(cam.findtext('pose').split()[2]) == pytest.approx(6.90)


def test_planner_steps_run_in_a_child_process():
    import multiprocessing
    from concurrent.futures import ProcessPoolExecutor
    import numpy as np
    from swarm_v4.planner.models import DroneState, PlannerConfig
    from swarm_v4.planner.mission import SwarmPlanner
    from swarm_v4.planner.process_job import run_planner_steps, PlannerFuture
    p = P.load_params(P.sim_params_path(4))
    pl = SwarmPlanner(PlannerConfig(**P.mission_planner_kwargs(p, control_lead_s=0.03)))
    for i, (x, y) in enumerate([(-0.6, -0.9), (0.6, -0.3), (-0.6, 0.3), (0.6, 0.9)]):
        pl.update(DroneState(f'D{i + 1}', np.array([x, y, 1.0]), np.zeros(3), 10.0, 0.02, 'TRACKING'))

    class Node:
        planner = pl
    node = Node()
    with ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn')) as ex:
        fut = PlannerFuture(ex.submit(run_planner_steps, pl, [('request', ('line',), {'ids': ['D1', 'D2', 'D3', 'D4']}),
                                                             ('plan_now', (10.0,), {})]), node)
        res = fut.result()
    assert res.status == 'ACQUIRE'
    assert node.planner is not pl and node.planner.status == 'ACQUIRE'     # the planned copy replaced the node's
