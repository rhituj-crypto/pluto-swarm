"""config/mission.yaml: one file for line and circle; formation.line / formation.circle sub-sections; per-task wave start gate."""
import dataclasses
import json
import os

import numpy as np
import pytest
import yaml

from swarm_v4 import params as P
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.planner.models import DroneState, PlannerConfig

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'swarm_v4', 'config')
STARTS = np.array([[-1.1, 0.1, 1.0], [-0.4, -0.3, 1.0], [0.4, 0.2, 1.0], [1.1, -0.2, 1.0]])


def load(name):
    return P.load_params(os.path.join(CFG, name))


def planner_cfg(name, **kw):
    return PlannerConfig(**{**P.mission_planner_kwargs(load(name), control_lead_s=0.06), **kw}).check()


def formation(**kw):
    data = {'formation': kw}
    P.validate(data)
    return P.planner_overrides(data)


# ------------------------------------------------------------------------------------ same as the accepted baselines
# tools/baseline/<name>.json: effective values of the old line / circle bench files. Accepted differences: the new circle_*
# fields, the line gate in settle_* (the circle gate moved to circle_settle_*), and the circle radius in the line dump.
@pytest.mark.parametrize('task,name,moved', [
    ('line', 'linex', {'min_circle_radius_m': 0.85}),
    ('circle', 'circle', {'settle_tol_m': 0.09, 'settle_speed_m_s': 0.10})])
def test_mission_yaml_equals_the_baseline_of_each_task(task, name, moved):
    with open(os.path.join(CFG, '..', '..', '..', 'tools', 'baseline', f'{name}.json')) as f:
        ref = json.load(f)
    p = load('mission.yaml')
    plain = lambda d: json.loads(json.dumps(d, default=lambda a: a.tolist()))
    lift4 = {'floor_assist_rearm_below_m': 0.10, 'floor_push_max_rc': 80.0, 'floor_push_rate_rc_s': 40.0,
             'ground_effect_fold': True, 'takeoff_full_down_windup_above_m': 0.05}   # 2026-12-03 tag lift4 (added on request)
    lift4['max_vel'] = 0.40      # 2026-12-04 tag vmax40 (on request): flight.max_speed_mps 0.35 -> 0.40
    lift4.update(floor_push_below_m=0.45, floor_push_delay_s=0.3)   # 2026-12-04 tag pushA
    # 2026-12-04 tag axisturn (on request): world turned 90 deg -> fence x +-1.5 / y +-2.0, line along y at (0.05, 0)
    lift4.update(min_xyz=[-1.5, -1.5, 0.42000000000000004], max_xyz=[1.5, 1.5, 2.0])   # + tag fence15
    assert plain(P.controller_overrides(p)) == {**ref['controller'], **lift4}
    fwland = {'land_style': 'firmware', 'land_fw_descent_mps': 0.50, 'land_fw_accel_mps2': 1.5,   # 2026-12-04 tag fwland
              'land_fw_touchdown_after_s': 2.0, 'land_fw_touchdown_vz_mps': -0.08, 'land_fw_touchdown_max_z_m': 0.15,
              'land_fw_timeout_s': 30.0, 'link_loss_land_s': 1.5}      # + tag backlog: 1.0 -> 1.5 s
    assert plain(P.supervisor_overrides(p)) == {**ref['supervisor'], 'area': [-1.5, 1.5, -1.5, 1.5], **fwland}
    pc = planner_cfg('mission.yaml')
    now = plain({f.name: getattr(pc, f.name) for f in dataclasses.fields(pc)})
    new = {'circle_center_xy': [0.0, 0.0], 'circle_settle_tol_m': 0.15, 'circle_settle_speed_m_s': 0.20}
    rot28 = {'rotation_period_s': 28.0, 'velocity_max': 0.40}   # + tag vmax40      # 2026-12-04 tag rot28 (on request): 24 s + 0.20 m wave hit the speed limit
    rot28.update(x_min=-1.5, x_max=1.5, y_min=-1.5, y_max=1.5, line_angle_deg=90.0, line_center_xy=[0.05, 0.0])  # axisturn
    assert now == {**ref['planner'], **new, **moved, **rot28}
    assert pc.start_gate(task) == (ref['planner']['settle_tol_m'], ref['planner']['settle_speed_m_s'])


# ------------------------------------------------------------------------------------------------------ the mapping
@pytest.mark.parametrize('text,deg', [('x', 0.0), ('y', 90.0), ('30', 30.0), ('-45.5', -45.5)])
def test_axis_mapping(text, deg):
    assert formation(line=yaml.safe_load(f'axis: {text}'))['line_angle_deg'] == deg


def test_sub_sections_map_to_the_planner_fields():
    out = formation(line={'center_xy': [0.1, -0.2], 'start_gate': {'tol_m': 0.08, 'speed_m_s': 0.11}},
                    circle={'radius_m': 0.9, 'center_xy': [0.2, 0.1], 'start_gate': {'tol_m': 0.2, 'speed_m_s': 0.3}})
    assert out == {'line_center_xy': (0.1, -0.2), 'settle_tol_m': 0.08, 'settle_speed_m_s': 0.11,
                   'min_circle_radius_m': 0.9, 'circle_center_xy': (0.2, 0.1),
                   'circle_settle_tol_m': 0.2, 'circle_settle_speed_m_s': 0.3}


def test_old_flat_keys_still_work():
    assert formation(line_angle_deg=90.0, line_center_xy=[0, 1], min_circle_radius_m=0.75, settle_tol_m=0.15,
                     settle_speed_m_s=0.2) == {'line_angle_deg': 90.0, 'line_center_xy': (0.0, 1.0),
                                               'min_circle_radius_m': 0.75, 'settle_tol_m': 0.15, 'settle_speed_m_s': 0.2}


@pytest.mark.parametrize('bad', [
    dict(line={'axis': 'z'}), dict(line={'axis': True}), dict(line={'angle': 0}), dict(line=3),
    dict(line={'center_xy': [0]}), dict(line={'start_gate': {'tol_m': 0.5}}), dict(line={'start_gate': {'tol': 0.1}}),
    dict(line={'start_gate': 0.1}), dict(line={'radius_m': 0.8}), dict(circle={'radius_m': 3.0}),
    dict(circle={'axis': 'x'}), dict(circle={'start_gate': {'speed_m_s': 0.0}}),
    dict(line={'axis': 'x'}, line_angle_deg=90.0),            # the same value set twice
    dict(circle={'radius_m': 0.8}, min_circle_radius_m=0.75)])
def test_bad_sub_sections_rejected(bad):
    with pytest.raises(ValueError, match='formation'):
        P.validate({'formation': bad})


# ------------------------------------------------------------------------------------------------------ the planner
def test_line_with_only_a_centre_runs_along_x():
    # without an axis the fixed line runs along x through the centre; mission.yaml's centre is (0.05, 0) since tag axisturn
    f, _ = choose_formation(STARTS[:3], 'line', planner_cfg('mission.yaml', line_angle_deg=None))
    assert f.angle == 0.0 and np.allclose(f.slots[:, 1], 0.0)


def test_circle_centre_is_used():
    f, _ = choose_formation(STARTS, 'circle', planner_cfg('mission.yaml', circle_center_xy=(0.2, 0.1)))
    assert f.center_xy == pytest.approx((0.2, 0.1))


def test_gate_falls_back_to_the_common_values():
    pc = PlannerConfig()
    assert pc.start_gate('circle') == pc.start_gate('line') == (0.09, 0.10)
    pc = PlannerConfig(circle_settle_tol_m=0.15)
    assert pc.start_gate('circle') == (0.15, 0.10) and pc.start_gate('line') == (0.09, 0.10)


@pytest.mark.parametrize('task,offset,speed,waves', [
    ('line', 0.05, 0.0, True), ('line', 0.12, 0.0, False), ('line', 0.05, 0.15, False),
    ('circle', 0.12, 0.0, True), ('circle', 0.05, 0.15, True), ('circle', 0.18, 0.0, False), ('circle', 0.05, 0.25, False)])
def test_planner_starts_the_wave_with_the_gate_of_its_task(task, offset, speed, waves):
    """Perfect followers to the slots, then every drone reports a height offset (m) and a speed (m/s)."""
    pl = SwarmPlanner(planner_cfg('mission.yaml'))
    ids = ['D1', 'D2', 'D3', 'D4']
    pos = dict(zip(ids, STARTS))
    vel = {d: np.zeros(3) for d in ids}
    off, t, at_slots_since = np.zeros(3), 0.0, None
    for d in ids:
        pl.update(DroneState(d, pos[d], vel[d], 0.0))
    pl.request(task)
    while t < 40.0:
        for d in ids:
            v = np.array([0.0, 0.0, speed]) if at_slots_since is not None else vel[d]
            pl.update(DroneState(d, pos[d] - off, v, t))
        out = pl.step(t)
        if out.status == 'WAVE':
            assert waves and at_slots_since is not None
            return
        assert out.status == 'ACQUIRE', (out.status, out.info)
        for d, s in out.setpoints.items():
            pos[d], vel[d] = s.position.copy(), s.velocity.copy()
        dist = max(np.linalg.norm(pos[d] - pl.formation.slots[pl.drone_slot[d]]) for d in ids)
        if at_slots_since is None and dist < 0.02:
            at_slots_since, off = t, np.array([0.0, 0.0, offset])
        if at_slots_since is not None and t - at_slots_since > 4.0:
            assert not waves
            return
        t += 0.02
    pytest.fail('never reached the slots')


def test_hardware_launch_default_is_mission_yaml():
    pytest.importorskip('launch_ros')
    import importlib.util
    path = os.path.join(CFG, '..', 'launch', 'hardware_mission.launch.py')
    spec = importlib.util.spec_from_file_location('hardware_mission_launch', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert os.path.samefile(mod._hardware_params_file(), os.path.join(CFG, 'mission.yaml'))
