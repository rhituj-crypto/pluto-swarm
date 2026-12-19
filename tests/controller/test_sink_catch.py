"""2026-12-01 (on request): sink catch + firmer height gains (pos_kp z 0.80, vel_kp z 1.2, vel_ki z 0.50)."""
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')


def flight():
    return Config(**PR.controller_overrides(PR.load_params(os.path.join(CFG, 'mission.yaml'))))


def thr(cfg, z, vz, phase='HOLD', ref_z=0.7):
    core = SwarmController(cfg)
    now = 100.0
    s = {'D1': State('D1', np.array([0.0, 0.0, z]), np.array([0.0, 0.0, vz]), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0.0, 0.0, ref_z]), np.zeros(3), np.zeros(3), now + 0.03, now)}
    out = core.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return out.commands['D1'].rc[3]


def test_flight_values():
    c = flight()
    assert list(c.pos_kp) == [2.0, 2.0, 0.8] and list(c.vel_kp) == [1.25, 1.25, 1.2]
    assert list(c.vel_ki) == [0.3, 0.3, 0.5] and c.sink_catch_kv == 0.8


def test_simulator_default_off():
    assert Config().sink_catch_kv == 0.0


def test_sink_gets_more_throttle_than_before():
    new = flight()
    old = flight()
    old.pos_kp = np.array([2.0, 2.0, 0.65]); old.vel_kp = np.array([1.25, 1.25, 1.0]); old.sink_catch_kv = 0.0
    hover = thr(new, 0.70, 0.0)
    d_new = thr(new, 0.45, -0.30) - hover
    d_old = thr(old, 0.45, -0.30) - thr(old, 0.70, 0.0)
    assert d_old == pytest.approx(35, abs=4)        # 0.25 m low, falling 0.3 m/s: the old catch
    assert d_new == pytest.approx(60, abs=5)        # new gains + sink catch
    assert d_new <= 75                              # still inside the +75 up limit


@pytest.mark.parametrize('z,vz', [(0.45, +0.10), (0.69, -0.30), (0.75, -0.30), (0.45, -0.03)])
def test_no_catch_when_not_both_low_and_falling(z, vz):
    a = flight()
    b = flight(); b.sink_catch_kv = 0.0
    assert thr(a, z, vz) == thr(b, z, vz)


def test_no_catch_in_land():
    a = flight()
    b = flight(); b.sink_catch_kv = 0.0
    assert thr(a, 0.30, -0.30, phase='LAND', ref_z=0.5) == thr(b, 0.30, -0.30, phase='LAND', ref_z=0.5)


def test_bad_value_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('pid:\n  sink_catch_kv: 9\n')
    with pytest.raises(ValueError):
        PR.load_params(str(f))
