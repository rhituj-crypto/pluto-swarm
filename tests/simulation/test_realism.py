"""simulation/realism.py (tag simreal, 2026-12-04): real-drone effects for the simulated plant."""
import copy

import numpy as np
import pytest

from swarm_v4.simulation.realism import (CameraRealism, Realism, load_realism, physics_overrides)
from swarm_v4.simulation.rigid_body import QuadParameters, RigidBodyQuad

IDS = ['D1', 'D2', 'D3', 'D4']
SECTIONS = ('physics', 'ground_effect', 'drones', 'battery', 'battery_jump', 'turbulence', 'room_air', 'link', 'camera')


def cfg_with(*on):
    cfg = copy.deepcopy(load_realism())
    for s in SECTIONS:
        cfg[s]['enabled'] = s in on
    return cfg


def bodies(z=0.0, armed=False, q=None):
    out = [RigidBodyQuad(np.array([0.8 * i - 1.2, 0.0, z]), q=q or QuadParameters()) for i in range(4)]
    for b in out:
        b.armed = armed
        b.on_ground = z <= 0.0
    return out


def test_default_file_loads_and_all_sections_exist():
    cfg = load_realism()
    for s in SECTIONS:
        assert s in cfg and 'enabled' in cfg[s]


def test_hooks_neutral_by_default_and_plant_unchanged():
    a, b = RigidBodyQuad(np.zeros(3)), RigidBodyQuad(np.zeros(3))
    b.thrust_gain, b.hover_bias_rc = 1.0, 0.0          # explicit neutral values = defaults
    for x in (a, b):
        x.armed = True
        x.set_rc((1520, 1490, 1500, 1580))
    for _ in range(300):
        a.step(0.01)
        b.step(0.01)
    assert np.allclose(a.p, b.p) and np.allclose(a.angles, b.angles)


def test_all_off_sets_neutral_hooks():
    R = Realism(cfg_with(), IDS, seed=1)
    bl = bodies(1.0, armed=True)
    R.step(0.0, 0.01, bl)
    for b in bl:
        assert b.hover_bias_rc == 0.0 and b.thrust_gain == 1.0 and b.max_thrust_scale == 1.0
        assert not np.any(b.ext_accel) and not np.any(b.ext_ang_acc) and not b.link_down


def test_physics_overrides_measured_airframe_and_headroom():
    o = physics_overrides(cfg_with('physics'))
    q = QuadParameters(**o).validate()
    assert q.mass_kg == pytest.approx(0.054)
    twr = 4 * q.k_thrust * q.max_motor_rad_s ** 2 / (q.mass_kg * 9.80665)
    assert twr == pytest.approx(1.48, rel=1e-6)
    assert physics_overrides(cfg_with()) == {}


def test_ground_effect_fades_with_height():
    R = Realism(cfg_with('ground_effect'), IDS, seed=1)
    gains = []
    for z in (0.0, 0.10, 0.25, 0.40, 1.0):
        bl = bodies(z, armed=True)
        R.step(0.0, 0.01, bl)
        gains.append(bl[0].thrust_gain)
    assert gains[0] == pytest.approx(1.08) and gains == sorted(gains, reverse=True)
    assert gains[3] < 1.006 and gains[4] < 1.0002


def test_per_drone_lines_give_need_minus_line():
    R = Realism(cfg_with('drones'), IDS, seed=1)
    bl = bodies(1.0, armed=True)
    R.step(0.0, 0.01, bl)
    bias = [b.hover_bias_rc for b in bl]
    # at 4.00 V: m2 1617+237x0.13 - (1625+256x0.13) = -10.5; m3 (repaired) needs +15 over its line
    assert bias[0] == pytest.approx(-10.5, abs=6)
    assert bias[2] == pytest.approx(15.0, abs=12)
    assert np.degrees(bl[2].angle_bias[0]) == pytest.approx(-1.2)


def test_battery_drains_and_low_pack_collapses_then_firmware_disarms():
    cfg = cfg_with('battery')
    cfg['battery']['start_v_per_cell'] = [3.70, 0.0]
    cfg['battery']['reading_sd_v'] = 0.0
    cfg['battery']['drain_v_per_s'] = 0.01                     # bodies are not stepped: load sits at its 0.3 floor
    R = Realism(cfg, IDS, seed=1)
    bl = bodies(1.0, armed=True)
    first = None
    disarmed = []
    for k in range(20000):
        disarmed += R.step(k * 0.01, 0.01, bl)
        if first is None:
            first = bl[0].hover_bias_rc
        if disarmed:
            break
    assert R.v_true[0] < 3.70
    assert bl[0].hover_bias_rc > first + 60                  # need rose steeply below the knee / collapse
    assert disarmed and not bl[disarmed[0][0]].armed           # firmware disarm at ~3.55 V


def test_battery_jump_mirrors_bridge_f1_and_settles():
    cfg = cfg_with('battery', 'battery_jump')
    cfg['battery']['reading_sd_v'] = 0.0
    cfg['battery']['drain_v_per_s'] = 0.0
    R = Realism(cfg, IDS, seed=2)
    bl = bodies(0.0, armed=False)
    R.step(0.0, 0.01, bl)
    for i, b in enumerate(bl):
        b.armed = True
        R.on_arm(i, 0.0)
    for k in range(1, 1200):                                   # 12 s: past the 6 s fast window
        R.step(k * 0.01, 0.01, bl)
    assert np.allclose(R.v_rep, R.v_true + R.jump_full, atol=1e-6)
    assert np.allclose(R.v_line, R.v_rep, atol=1e-6)


def test_turbulence_downstream_drone_wobbles_more_with_room_air():
    R = Realism(cfg_with('turbulence', 'room_air'), ['D1', 'D2'], seed=1)
    bl = [RigidBodyQuad(np.array([0.0, y, 1.0])) for y in (-0.4, 0.4)]
    for b in bl:
        b.armed = True
    R.step(0.0, 0.01, bl)
    up, down = R.tilt_target
    assert down > 2 * up


def test_downwash_pushes_drone_below():
    R = Realism(cfg_with('turbulence'), ['D1', 'D2'], seed=1)
    R.lat_per_tilt = R.vert_per_tilt = 0.0
    bl = [RigidBodyQuad(np.array([0.0, 0.0, 0.6])), RigidBodyQuad(np.array([0.0, 0.0, 1.0]))]
    for b in bl:
        b.armed = True
    R.step(0.0, 0.01, bl)
    assert bl[0].ext_accel[2] < -0.5 and bl[1].ext_accel[2] == pytest.approx(0.0)


def test_link_cycle_stalls_and_shared_drops():
    cfg = cfg_with('link')
    cfg['link']['drop_per_cycle'] = 0.5
    R = Realism(cfg, IDS, seed=5)
    bl = bodies(1.0, armed=True)
    for k in range(int(300 / 0.01)):
        R.step(k * 0.01, 0.01, bl)
    starts = sorted({e[0] for e in R.link_events if e[3] == 'shared drop'})
    assert 4 <= len(starts) <= 16                              # ~19 cycles x 0.5
    assert all(0.04 <= e[2] <= 0.6 for e in R.link_events)


def test_link_window_drops_packets():
    b = RigidBodyQuad(np.zeros(3))
    b.armed = True
    b.link_down.append((0.0, 0.5))
    b.set_rc((1500, 1500, 1500, 1600))
    assert b.packets_lost == 1


def test_camera_floor_misses_spinup_and_stalls():
    cfg = cfg_with('camera')
    cfg['camera']['floor_miss_per_s'] = 5.0
    cfg['camera']['spinup_loss_prob'] = 1.0
    cfg['camera']['stall_period_s'] = 5.0
    C = CameraRealism(cfg, IDS, seed=1)
    C.arm('D1', 10.0)
    assert C.hidden('D1', 10.3) and not C.hidden('D1', 9.9)
    hidden_floor = stalled = 0
    for k in range(400):
        t = 20 + k * 0.05
        C.update(t, {'D2': 0.0, 'D3': 1.0})
        hidden_floor += C.hidden('D2', t)
        assert not C.hidden('D3', t)                           # airborne tags are never 'floor' misses
        stalled += C.stalled(t)
    assert hidden_floor > 0 and stalled > 0
    assert not CameraRealism(cfg_with(), IDS).hidden('D1', 0.0)
