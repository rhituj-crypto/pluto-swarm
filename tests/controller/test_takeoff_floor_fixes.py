"""2026-12-01 19:3x (on request): take-off fixes a/b/c after marker 3 stuck on the floor (live_20261201_191858, 192120, 192212).

a) after a HOLD in TAKEOFF / SETTLE the ramp resumes at max(current height, ramp height when the hold began)
b) the re-lift push also helps a drone stuck near the floor in TAKEOFF / SETTLE
c) no controller floor row below 0.30 m while the take-off floor tolerance applies (hopping drone -> tier-2 emergency)
"""
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController
from swarm_v4.nodes.v4_executive_node import profile_time_at, resume_ramp_start, takeoff_profile

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')


def flight_cfg():
    p = PR.load_params(os.path.join(CFG, 'mission.yaml'))
    return Config(**PR.controller_overrides(p))


def step(c, now, phase, z, vz=0.0, ref_z=0.7):
    s = {'D1': State('D1', np.array([0.0, 0.0, z]), np.array([0.0, 0.0, vz]), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0.0, 0.0, ref_z]), np.zeros(3), np.zeros(3), now + 0.03, now)}
    return c.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)


# ---------------------------------------------------------------- c) floor row
def test_flight_file_sets_floor_row_030():
    assert flight_cfg().floor_row_free_below_m == 0.30
    assert Config().floor_row_free_below_m == 0.0          # simulator default unchanged


def test_hopping_drone_on_the_floor_was_a_tier2_emergency_and_is_not_any_more():
    # live_20261201_191858 marker 2: z 0.02 m, vz -0.79 m/s in TAKEOFF -> floor row needed +1.72 m/s^2 (cap +1.0)
    old = step(SwarmController(Config(max_accel_z=1.0)), 100.0, 'TAKEOFF', 0.02, -0.79)
    assert old.diagnostics.get('emergency') is True
    new = step(SwarmController(Config(max_accel_z=1.0, floor_row_free_below_m=0.30)), 100.0, 'TAKEOFF', 0.02, -0.79)
    assert new.status == 'SAFE_CANDIDATE', new.reason
    assert not new.diagnostics.get('emergency')


def test_floor_row_still_active_above_030_and_in_cruise():
    c = SwarmController(Config(max_accel_z=1.0, floor_row_free_below_m=0.30))
    hi = step(c, 100.0, 'TAKEOFF', 0.35, -1.2)              # above 0.30: the row is kept
    assert hi.diagnostics.get('emergency') is True or hi.diagnostics.get('tier', 0) > 0 or hi.diagnostics.get('modified_by_safety')
    rows_free = c.safety._constraints(['D1'], np.array([[0.0, 0.0, 0.1]]), np.zeros((1, 3)), np.array([0.01]), 0, -0.10)[2]
    rows_cruise = c.safety._constraints(['D1'], np.array([[0.0, 0.0, 0.5]]), np.zeros((1, 3)), np.array([0.01]), 0, None)[2]
    assert rows_free.count('geofence_low') == 2 * 4        # x and y floors kept, z floor gone (4 horizons)
    assert rows_cruise.count('geofence_low') == 3 * 4      # cruise (min_z None): all kept


def test_bad_floor_value_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('takeoff:\n  floor_row_free_below_m: 0.9\n')
    with pytest.raises(ValueError):
        PR.load_params(str(f))


# ---------------------------------------------------------------- b) take-off push
def core(push=40.0):
    return SwarmController(Config(relift_push_rc=push))


def test_stuck_near_floor_in_takeoff_gets_the_push_after_2s():
    c = core()
    assert c.relift_rc('D1', 0.05, 'TAKEOFF', 10.0, ref_z=0.40) == 0.0
    assert c.relift_rc('D1', 0.08, 'TAKEOFF', 11.9, ref_z=0.50) == 0.0
    assert c.relift_rc('D1', 0.10, 'TAKEOFF', 12.1, ref_z=0.55) == 40.0
    assert c.relift_rc('D1', 0.40, 'SETTLE', 13.0, ref_z=0.70) == 40.0     # below the 0.45 release
    assert c.relift_rc('D1', 0.50, 'SETTLE', 13.5, ref_z=0.70) == 40.0     # released: fade starts at full
    assert c.relift_rc('D1', 0.60, 'SETTLE', 14.25, ref_z=0.70) == pytest.approx(20.0)
    assert c.relift_rc('D1', 0.70, 'SETTLE', 15.1, ref_z=0.70) == 0.0


def test_no_takeoff_push_when_following_the_ramp_or_outside_takeoff():
    c = core()
    for k in range(40):                                                     # lags only 0.10 m: normal lift-off
        z = 0.01 * k
        assert c.relift_rc('D1', z, 'TAKEOFF', 10.0 + 0.1 * k, ref_z=z + 0.10) == 0.0
    h = core()
    for k in range(40):                                                     # HOVER/HOLD: only the old sink trigger
        assert h.relift_rc('D1', 0.05, 'HOLD', 10.0 + 0.1 * k, ref_z=0.70) == 0.0
    o = core(0.0)                                                           # push 0 = off (simulator)
    for k in range(40):
        assert o.relift_rc('D1', 0.05, 'TAKEOFF', 10.0 + 0.1 * k, ref_z=0.70) == 0.0


def test_takeoff_push_once_until_the_drone_has_flown_high():
    c = core()
    c.relift_rc('D1', 0.05, 'TAKEOFF', 0.0, ref_z=0.7)
    assert c.relift_rc('D1', 0.05, 'TAKEOFF', 2.1, ref_z=0.7) == 40.0
    assert c.relift_rc('D1', 0.05, 'TAKEOFF', 10.2, ref_z=0.7) == 40.0     # > 8 s: gives up (fade from full)
    for t in (12.0, 13.0, 15.0, 20.0):
        assert c.relift_rc('D1', 0.05, 'TAKEOFF', t, ref_z=0.7) == 0.0      # no second take-off episode
    c.relift_rc('D1', 0.70, 'SETTLE', 21.0, ref_z=0.7)                      # flew high: the normal sink push is armed
    assert c.relift_rc('D1', 0.20, 'SETTLE', 22.0, ref_z=0.7) == 40.0


def test_takeoff_push_reaches_the_throttle_via_step():
    a, b = SwarmController(Config()), core(40.0)
    for c in (a, b):                                        # tick at 25 Hz for 2.2 s (a long gap blocks the loop)
        for k in range(55):
            step(c, 100.0 + 0.04 * k, 'TAKEOFF', 0.05, ref_z=0.5)
    ta = step(a, 102.2, 'TAKEOFF', 0.05, ref_z=0.5)
    tb = step(b, 102.2, 'TAKEOFF', 0.05, ref_z=0.5)
    assert tb.diagnostics.get('relift_rc', {}).get('D1') == 40.0
    assert tb.commands['D1'].rc[3] - ta.commands['D1'].rc[3] == pytest.approx(40, abs=2)


# ---------------------------------------------------------------- a) ramp resume
HZ, V, A = 0.70, 0.20, 0.12


def ramp_z(now, t_start):
    return takeoff_profile(max(0.0, now - t_start), HZ, V, A)[0]


def test_drone_on_the_floor_keeps_its_ramp_progress():
    t_start, hold_t0, now = 0.0, 4.0, 6.0                  # ramp at ~0.45 m when the hold began, drone still at 0.05
    z_hold = ramp_z(hold_t0, t_start)
    new = resume_ramp_start(now, hold_t0, t_start, 0.05, HZ, V, A)
    assert ramp_z(now, new) == pytest.approx(z_hold, abs=1e-3)
    old = now - profile_time_at(0.05, HZ, V, A)            # the old rule: back to the bottom
    assert ramp_z(now, old) == pytest.approx(0.05, abs=1e-3)


def test_drone_above_its_ramp_resumes_at_its_own_height():
    new = resume_ramp_start(6.0, 4.0, 0.0, 0.62, HZ, V, A)
    assert ramp_z(6.0, new) == pytest.approx(0.62, abs=1e-3)


def test_drone_not_started_keeps_its_stagger_and_unknown_hold_is_the_old_rule():
    assert resume_ramp_start(6.0, 4.0, 5.0, 0.0, HZ, V, A) == pytest.approx(7.0)   # starts 1 s after the resume
    assert resume_ramp_start(6.0, None, 0.0, 0.30, HZ, V, A) == pytest.approx(6.0 - profile_time_at(0.30, HZ, V, A))


def test_executive_uses_it():
    src = open(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'swarm_v4', 'nodes', 'v4_executive_node.py')).read()
    assert 'resume_ramp_start(now, self.hold_t0, self.t_start[d]' in src
    assert "if sm == 'HOLD':" in src
