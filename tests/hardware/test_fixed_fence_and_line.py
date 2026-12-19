"""Fixed x/y geofence (never shrunk by position sigma) and the LINE fixed along world x, centred at (0, camera y).
Uses the flight config mission.yaml: fence x +-2.0 / y +-1.5 m, hover 1.00 m, wave +-0.20 m, spacing 0.75 m."""
import math
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController
from swarm_v4.controller.supervisor import SupervisorConfig
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.planner.models import PlannerConfig

HERE = os.path.dirname(os.path.abspath(__file__))
MISSION = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'mission.yaml')
T = 100.0


def flight_params():
    return PR.load_params(MISSION)


def planner_cfg(p=None, **extra):
    p = p or flight_params()
    return PlannerConfig(**{**PR.mission_planner_kwargs(p), **extra}).check()


def one_drone(x, y, sigma, z=1.0):
    s = {'D1': State('D1', np.array([x, y, z]), np.zeros(3), T + 0.03, T, sigma)}
    r = {'D1': Reference('D1', np.array([x, y, z]), np.zeros(3), np.zeros(3), T + 0.03, T)}
    h = {'D1': Heading(0.0, T, T)}
    return s, r, h


# ------------------------------------------------------------------------------------------------ fixed geofence
def test_flight_config_fence_is_the_geofence_and_z_is_unchanged():
    p = flight_params()
    c = Config(**PR.controller_overrides(p))
    # 2026-12-04 (tag axisturn): world turned 90 deg, long camera side = y -> fence x +-1.5 / y +-2.0 (was x +-2.0 / y +-1.5)
    # 2026-12-04 tag fence15: fence x +-1.5 / y +-1.5 (3 x 3)
    assert c.min_xyz == pytest.approx((-1.5, -1.5, 0.42)) and c.max_xyz == pytest.approx((1.5, 1.5, 2.00))
    s = SupervisorConfig(**PR.supervisor_overrides(p))
    assert s.area == pytest.approx((-1.5, 1.5, -1.5, 1.5)) and s.z_range == pytest.approx((-0.10, 2.02))
    pc = planner_cfg(p)
    assert pc.xy_margin() == 0.0 and pc.boundary_margin == pytest.approx(0.22)
    for x, y in ((0.0, 1.49), (0.0, -1.49), (1.49, 0.0), (-1.49, 0.0), (1.5, 1.5)):
        assert pc.inside(np.array([x, y, 1.0])), (x, y)
    for x, y in ((0.0, 1.51), (-1.51, 0.0)):
        assert not pc.inside(np.array([x, y, 1.0])), (x, y)
    assert not pc.inside(np.array([0.0, 0.0, 0.41])) and not pc.inside(np.array([0.0, 0.0, 2.01]))   # z: 0.42..2.00


@pytest.mark.parametrize('x,y', [(1.45, 0.0), (-1.45, 0.0), (0.0, 1.45), (0.0, -1.45)])
@pytest.mark.parametrize('sigma', [0.01, 0.10, 0.30])
def test_large_sigma_does_not_move_the_controller_fence(x, y, sigma):
    """Old code: wall - 3 sigma (sigma 0.10 -> +-1.20, 0.30 -> +-0.60) excluded a drone at 1.45 m (GEOFENCE_CURRENT)."""
    cfg = Config(min_xyz=(-1.5, -1.5, 0.42), max_xyz=(1.5, 1.5, 2.0), max_sigma_m=1.0)   # sigma gate off: test the fence
    out = SwarmController(cfg).step(T, *one_drone(x, y, sigma))
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert out.excluded == {}
    ref = SwarmController(cfg).step(T, *one_drone(x, y, 0.01))
    assert np.allclose(out.commands['D1'].accel, ref.commands['D1'].accel, atol=1e-6)   # sigma does not push it in
    assert out.commands['D1'].rc == ref.commands['D1'].rc


@pytest.mark.parametrize('sigma', [0.01, 0.30])
def test_outside_the_fixed_fence_is_still_excluded(sigma):
    cfg = Config(min_xyz=(-1.5, -1.5, 0.42), max_xyz=(1.5, 1.5, 2.0), max_sigma_m=1.0)
    out = SwarmController(cfg).step(T, *one_drone(1.70, 0.0, sigma))     # 0.20 m out (> 0.15 m recovery band)
    assert out.excluded == {'D1': 'GEOFENCE_CURRENT D1'}


def test_simulation_defaults_keep_the_old_planner_margins():
    pc = PlannerConfig()
    assert pc.boundary_margin_xy is None and pc.xy_margin() == pc.boundary_margin
    assert pc.line_angle_deg is None and pc.line_center_xy is None


# ------------------------------------------------------------------------------------------------- fixed line
LAYOUTS = [
    [(-0.7, 0.0), (0.0, 0.0), (0.7, 0.0)],                 # row along x
    [(0.03, 0.04), (0.67, -0.59), (-0.62, 0.72)],          # diagonal (live_20261201_035801)
    [(-0.5, -0.5), (0.5, 0.5)],
    [(1.0, 0.6), (1.0, -0.6), (-1.0, 0.0), (0.0, 0.9)],    # scattered, 4 drones
    [(0.0, -0.9), (0.0, -0.3), (0.0, 0.3), (0.0, 0.9)],    # already along y
]


@pytest.mark.parametrize('layout', LAYOUTS)
def test_line_is_along_y_through_the_camera_for_any_start_layout(layout):
    # 2026-12-04 (tag axisturn): the line runs along world y (long camera side), centre (0.05, 0) = old (0, -0.05) turned
    pc = planner_cfg()
    starts = np.array([[x, y, 0.0] for x, y in layout])
    f, assign = choose_formation(starts, 'line', pc)
    assert math.degrees(f.angle) == pytest.approx(90.0)
    assert f.center_xy == pytest.approx((0.05, 0.0))
    assert np.allclose(f.slots[:, 0], 0.05, atol=1e-9)                    # every slot on x = 0.05
    ys = np.sort(f.slots[:, 1])
    assert np.allclose(np.diff(ys), pc.nominal_spacing)
    assert np.mean(ys) == pytest.approx(0.0, abs=1e-9)
    assert np.allclose(f.slots[:, 2], pc.hover_z)
    assert sorted(assign.tolist()) == list(range(len(layout)))           # one drone per slot


def test_fixed_line_does_not_search_when_it_does_not_fit():
    pc = planner_cfg()
    starts = np.array([[0.0, y, 0.0] for y in (-0.9, -0.3, 0.3, 0.9)])
    with pytest.raises(ValueError, match='Fixed line .* does not fit'):
        choose_formation(starts, 'line', pc, spacing=1.30)                 # 3.9 m long: cannot fit, must not rotate


def test_circle_is_unchanged_by_the_line_settings():
    p = flight_params()
    fixed = planner_cfg(p)
    free = planner_cfg(p, line_angle_deg=None, line_center_xy=None)
    for layout in LAYOUTS:
        starts = np.array([[x, y, 0.0] for x, y in layout])
        a, ia = choose_formation(starts, 'circle', fixed)
        b, ib = choose_formation(starts, 'circle', free)
        assert np.allclose(a.slots, b.slots) and a.angle == b.angle and (ia == ib).all()


def test_without_the_setting_the_line_still_searches():
    pc = planner_cfg(line_angle_deg=None, line_center_xy=None)
    f, _ = choose_formation(np.array([[-0.7, 0, 0], [0, 0, 0], [0.7, 0, 0]], float), 'line', pc)
    assert abs(math.sin(f.angle)) < 0.5                                   # old behaviour: line along x for this row


# ------------------------------------------------------------------------------------------- flight values and camera
# hover 1.00 m, wave amplitude 0.20 m, spacing 0.75 m, D455 at 2.922 m (hardware.yaml), 1280 x 720 calibration.
D455_HFOV_DEG = math.degrees(2 * math.atan(1280 / (2 * 640.998657)))


def flight_planner_with_camera(**extra):
    from swarm_v4.simulation.marker_vision import CameraConfig
    pc = planner_cfg(**extra)
    # 2026-12-04 (tag axisturn): mount_yaw ~92 deg -> the launch gives the planner the long image side along world y
    fx = 640.0 / math.tan(math.radians(D455_HFOV_DEG) / 2)
    cam = CameraConfig(camera_z_m=2.922, horizontal_fov_deg=math.degrees(2 * math.atan(360.0 / fx)), marker_side_m=0.058,
                       width=720, height=1280)
    pc.camera_wave_bounds_xy = cam.visible_bounds(pc.hover_z + pc.wave_amplitude, buffer_m=0.058 * 0.7)
    return pc


def test_final_flight_values():
    pc = flight_planner_with_camera()
    assert (pc.hover_z, pc.wave_amplitude, pc.nominal_spacing) == pytest.approx((1.00, 0.20, 0.75))
    assert pc.hover_z - pc.wave_amplitude > pc.z_min + pc.boundary_margin       # trough 0.80 > floor 0.42


@pytest.mark.parametrize('n', [2, 3, 4])
def test_lines_plan_along_y_at_the_final_values(n):
    pc = flight_planner_with_camera()
    f, _ = choose_formation(np.array([[0.0, y, 0.0] for y in np.linspace(-1.1, 1.1, n)]), 'line', pc)
    assert math.degrees(f.angle) == pytest.approx(90.0) and np.allclose(f.slots[:, 0], 0.05, atol=1e-9)
    x0, x1, y0, y1 = pc.camera_wave_bounds_xy
    assert (f.slots[:, 1] >= y0).all() and (f.slots[:, 1] <= y1).all()


def test_four_drone_line_along_x_is_refused_with_a_clear_message():
    """A 2.25 m line does not fit the camera's narrower x view (short side since tag axisturn)."""
    pc = flight_planner_with_camera(line_angle_deg=0.0)
    with pytest.raises(ValueError, match=r'Fixed line .*4 drones at 0\.75 m, hover 1\.00 m.* camera view'):
        choose_formation(np.array([[x, 0.0, 0.0] for x in (-0.9, -0.3, 0.3, 0.9)]), 'line', pc)


@pytest.mark.parametrize('n', [2, 3, 4])
def test_circles_still_plan_at_the_final_values(n):
    f, _ = choose_formation(np.array([[x, 0.0, 0.0] for x in np.linspace(-0.6, 0.6, n)]), 'circle',
                            flight_planner_with_camera())
    assert f.task == 'circle' and len(f.slots) == n and f.radius == pytest.approx(0.85)
