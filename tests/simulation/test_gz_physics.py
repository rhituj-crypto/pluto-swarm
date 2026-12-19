"""simulation/gz_physics.py (physics:=gazebo, 2026-12-05): Gazebo DART rigid-body physics in lockstep."""
import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from swarm_v4.simulation.gz_physics import GzBody, build_physics_world
from swarm_v4.simulation.rigid_body import LinkModel, QuadParameters


def test_world_sdf_has_gravity_free_drones_and_floor_collision():
    xml = build_physics_world(['D1', 'D2'], {'D1': (0.1, 0.2, 0.0), 'D2': (-0.5, 0.0, 0.0)}, 0.0234)
    root = ET.fromstring(xml)
    world = root.find('world')
    assert world.findtext('gravity').split()[2].startswith('-9.8')
    names = [i.findtext('name') for i in world.findall('include')]
    assert names == ['D1', 'D2']
    assert all(i.find('static') is None for i in world.findall('include'))      # free bodies, not static
    assert world.find("model[@name='floor']/link/collision") is not None
    assert float(world.find('physics/max_step_size').text) == pytest.approx(0.002)


def test_gzbody_prepares_fc_rc_with_realism_hooks_without_moving():
    b = GzBody(np.array([0.0, 0.0, 0.0]), q=QuadParameters(), link=LinkModel())
    b.armed = True
    b.hover_bias_rc = 30.0                 # drone short of thrust: FC sees 30 counts less
    b.angle_bias = np.radians([1.0, 0.0])
    b.set_rc((1500, 1500, 1500, 1600))
    b.step(0.01)
    assert b.fc_rc[3] == pytest.approx(1570.0)
    assert b.fc_rc[0] == pytest.approx(1500 + math.radians(1.0) * 350)
    assert np.allclose(b.p, 0.0)          # Gazebo moves it, not GzBody.step


def test_gazebo_lockstep_hover():
    pytest.importorskip('gz.sim8')
    from swarm_v4.simulation.gz_physics import GazeboSwarm
    q = QuadParameters()
    bodies = {'D1': GzBody(np.array([0.0, 0.0, 0.0]), q=q, link=LinkModel())}
    sw = GazeboSwarm(bodies, ['D1'], q, log=lambda *a: None)
    try:
        b = bodies['D1']
        for _ in range(100):                                   # 1 s disarmed: stays on the floor
            b.step(0.01)
            sw.step(0.01)
        assert abs(b.p[2]) < 0.01 and b.on_ground
        b.armed = True
        integ = 0.0
        for k in range(600):                                   # climb to 0.5 m with a simple height loop
            ez = 0.5 - b.p[2]
            integ += ez * 0.01
            b.set_rc((1500, 1500, 1500, float(np.clip(1500 + 75 * (2 * ez - 2 * b.v[2] + 0.5 * integ), 1000, 2000))))
            b.step(0.01)
            sw.step(0.01)
        assert b.p[2] == pytest.approx(0.5, abs=0.08)
        assert np.max(np.abs(b.angles[:2])) < math.radians(2)
        assert abs(b.angles[2]) < math.radians(2)              # reaction torques balanced: no yaw spin
        assert b.t == pytest.approx(7.0)
    finally:
        sw.close()
