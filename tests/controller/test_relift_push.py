"""2026-12-01 (on request): re-lift push for a drone that sank close to the floor, and looser take-off time limits."""
import os
import re

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'src', 'swarm_v4')
CFG = os.path.join(SRC, 'config')


def core(push=40.0):
    return SwarmController(Config(relift_push_rc=push))


def test_simulator_default_is_off():
    c = SwarmController(Config())
    assert Config().relift_push_rc == 0.0
    assert c.relift_rc('D1', 0.1, 'HOLD', 1.0) == 0.0


def test_flight_config_sets_40():
    p = PR.load_params(os.path.join(CFG, 'mission.yaml'))
    assert Config(**PR.controller_overrides(p)).relift_push_rc == 40.0


def test_bad_value_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('takeoff:\n  relift_push_rc: 200\n')
    with pytest.raises(ValueError):
        PR.load_params(str(f))


def test_no_push_on_the_first_lift_off_before_the_drone_was_high():
    c = core()
    for k, z in enumerate([0.0, 0.05, 0.15, 0.25, 0.35]):
        assert c.relift_rc('D1', z, 'TAKEOFF', 10.0 + k * 0.1) == 0.0


def test_sink_after_climbing_gets_the_push_until_back_up_then_fades():
    c = core()
    t = 10.0
    for z in (0.2, 0.5, 0.9, 0.7, 0.5, 0.35):                 # climbed, sinking but still above 0.30
        assert c.relift_rc('D1', z, 'TAKEOFF', t) == 0.0
        t += 0.1
    assert c.relift_rc('D1', 0.25, 'TAKEOFF', t) == 40.0      # below 0.30: push
    assert c.relift_rc('D1', 0.13, 'TAKEOFF', t + 3.0) == 40.0
    assert c.relift_rc('D1', 0.40, 'SETTLE', t + 4.0) == 40.0  # still below the 0.45 release
    assert c.relift_rc('D1', 0.50, 'SETTLE', t + 5.0) == 40.0  # released this tick: fade starts at full
    assert c.relift_rc('D1', 0.60, 'SETTLE', t + 5.75) == pytest.approx(20.0)
    assert c.relift_rc('D1', 0.70, 'SETTLE', t + 6.6) == 0.0
    assert c.relift_rc('D1', 0.20, 'HOVER', t + 20.0) == 40.0  # a later sink gets it again


def test_never_in_land_and_land_disarms_it():
    c = core()
    c.relift_rc('D1', 0.7, 'HOVER', 1.0)
    assert c.relift_rc('D1', 0.1, 'LAND', 2.0) == 0.0
    assert c.relift_rc('D1', 0.1, 'HOLD', 3.0) == 0.0         # after a LAND it must fly high again first


def test_gives_up_after_max_s_and_needs_to_fly_high_again():
    c = core()
    c.relift_rc('D1', 0.7, 'HOVER', 0.0)
    assert c.relift_rc('D1', 0.1, 'HOVER', 1.0) == 40.0
    assert c.relift_rc('D1', 0.1, 'HOVER', 9.5) == 40.0       # > 8 s: gives up, fade starts at full
    assert c.relift_rc('D1', 0.1, 'HOVER', 10.25) == pytest.approx(20.0)
    assert c.relift_rc('D1', 0.1, 'HOVER', 12.0) == 0.0
    assert c.relift_rc('D1', 0.1, 'HOVER', 13.0) == 0.0


def test_per_drone_state():
    c = core()
    c.relift_rc('D1', 0.7, 'HOVER', 0.0)
    c.relift_rc('D2', 0.7, 'HOVER', 0.0)
    assert c.relift_rc('D1', 0.1, 'HOVER', 1.0) == 40.0
    assert c.relift_rc('D2', 0.7, 'HOVER', 1.0) == 0.0


def step(c, now, phase, z, ref_z=0.7):
    s = {'D1': State('D1', np.array([0.0, 0.0, z]), np.zeros(3), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0.0, 0.0, ref_z]), np.zeros(3), np.zeros(3), now + 0.03, now)}
    out = c.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return out.commands['D1'].rc[3], out.diagnostics


def test_push_reaches_the_throttle_command():
    a, b = core(0.0), core(40.0)
    now = 100.0
    for c in (a, b):
        step(c, now, 'HOLD', 0.7)                              # was high
    ta, _ = step(a, now + 0.02, 'HOLD', 0.15)
    tb, diag = step(b, now + 0.02, 'HOLD', 0.15)
    assert tb - ta == pytest.approx(40, abs=2)
    assert diag.get('relift_rc', {}).get('D1') == 40.0


def _src(name):
    return open(os.path.join(SRC, 'swarm_v4', 'nodes', name)).read()


def test_executive_take_off_limits_loosened():
    # 2026-12-04 (tag mvyaml): the numbers moved to mission.yaml mission_timing; the code uses the keys, the values are unchanged
    s = _src('v4_executive_node.py')
    assert "ramp_s + self.stagger * self.n + tt['extra_s'] + tt['per_drone_s'] * self.n" in s
    assert "no_rise_after_s=ti['no_rise_s']" in s
    assert "now - self.takeoff_t0 > st['min_since_takeoff_s']" in s and "st['base_s'] + st['per_drone_s'] * self.n" in s
    from swarm_v4 import params as P
    mt = P.mission_timing(P.load_params(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src',
                                                     'swarm_v4', 'config', 'mission.yaml')))
    assert (mt['takeoff_timeout']['extra_s'], mt['takeoff_timeout']['per_drone_s']) == (12.0, 6.0)
    assert mt['takeoff_identity']['no_rise_s'] == 15.0
    assert (mt['settle_timeout']['min_since_takeoff_s'], mt['settle_timeout']['base_s'],
            mt['settle_timeout']['per_drone_s']) == (25.0, 15.0, 3.0)
