"""2026-12-02 (tag liftfix, on request): (A) a lone slow lift-off is not an IDENTITY_MISMATCH; (B) floor assist +20
per drone until it has lifted above 0.20 m, then ramped out (overshoot guard), replacing the bridge full-pack +20."""
import os

import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, SwarmController
from swarm_v4.hardware.config import DRONE_DEFAULTS
from swarm_v4.state_layer import rgbd_perception as P

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')
IDS = ['D1', 'D2', 'D3', 'D4']
STAGGER = 2.0


def run(lat, late_alone_ok=True, t_end=20.0):
    """Drone i is commanded at i*STAGGER; its marker rises 0.20 m at command + lat[marker]. Returns evaluate() at t_end."""
    m = P.IdentityMonitor(IDS, tol_s=0.8, rise_m=0.15, spurious_m=0.15, hold_s=0.3, baseline_n=10,
                          no_rise_after_s=15.0, late_alone_ok=late_alone_ok)
    cmd = {d: i * STAGGER for i, d in enumerate(IDS)}
    t, bad = 0.0, []
    while t <= t_end:
        for d in IDS:
            if t >= cmd[d]:
                m.commanded(d, cmd[d])
            m.observe(d, t, 0.20 if d in lat and t >= lat[d] else 0.0)
        bad = m.evaluate(t)
        t = round(t + 0.05, 2)
    return bad, m


def test_lone_slow_riser_is_not_a_mismatch_with_late_alone_ok():
    # live_20261202_232151: D3 rose 4.35 s after its command, the others ~0.9 s
    lat = {'D1': 0.0 + 0.9, 'D2': 2.0 + 0.9, 'D3': 4.0 + 4.35, 'D4': 6.0 + 0.9}
    bad, m = run(lat)
    assert bad == [] and m.slow == {'D3'}


def test_old_behaviour_still_flags_the_slow_riser():
    lat = {'D1': 0.9, 'D2': 2.9, 'D3': 8.35, 'D4': 6.9}
    bad, _ = run(lat, late_alone_ok=False)
    assert bad == ['D3']


def test_real_swap_is_still_caught():
    # D2 and D3 carry each other's markers: marker D3 rises when D2 is commanded (early), marker D2 a stagger late
    lat = {'D1': 0.9, 'D3': 2.0 + 0.9, 'D2': 4.0 + 0.9, 'D4': 6.9}
    bad, m = run(lat)
    assert set(bad) == {'D2', 'D3'} and not m.slow


def test_marker_that_never_rises_still_fails_after_no_rise_limit():
    lat = {'D1': 0.9, 'D2': 2.9, 'D4': 6.9}
    bad, _ = run(lat, t_end=4.0 + 15.5)
    assert 'D3' in bad


def test_executive_node_uses_late_alone_ok():
    src = open(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'swarm_v4', 'nodes', 'v4_executive_node.py')).read()
    # 2026-12-04 (tag mvyaml): late_alone_ok comes from mission.yaml mission_timing.takeoff_identity (true)
    assert "late_alone_ok=ti['late_alone_ok']" in src and "'SLOW_LIFTOFF'" in src
    from swarm_v4 import params as P
    p = P.load_params(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'mission.yaml'))
    assert P.mission_timing(p)['takeoff_identity']['late_alone_ok'] is True


def fa(z_seq, phases, dt=0.1, add=20.0):
    c = Config(floor_assist_rc=add)
    k = SwarmController(c)
    out = []
    for i, (z, ph) in enumerate(zip(z_seq, phases)):
        out.append(round(k.floor_assist_rc('D1', z, ph, i * dt), 3))
    return out


def test_floor_assist_full_on_the_floor_then_ramped_out_after_liftoff():
    z = [0.02, 0.05, 0.10, 0.19, 0.21, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.15]
    out = fa(z, ['TAKEOFF'] * len(z))
    assert out[:4] == [20.0] * 4                       # on the floor / below 0.20 m
    assert out[4] == 20.0 and out[5] == pytest.approx(16.0) and out[8] == pytest.approx(4.0)
    assert out[9] == 0.0 and out[10] == 0.0
    assert out[11] == 0.0                              # latched: dropping below 0.20 m again does not bring it back


def test_floor_assist_reset_by_land_and_off_outside_takeoff():
    out = fa([0.3, 0.3, 0.3, 0.05, 0.05, 0.05], ['TAKEOFF', 'TAKEOFF', 'TAKEOFF', 'LAND', 'ACQUIRE', 'TAKEOFF'])
    assert out[3] == 0.0 and out[4] == 0.0 and out[5] == 20.0


def test_floor_assist_off_by_default():
    assert Config().floor_assist_rc == 0.0
    assert fa([0.05, 0.05], ['TAKEOFF', 'TAKEOFF'], add=0.0) == [0.0, 0.0]


@pytest.mark.parametrize('name', ['mission.yaml', 'sim_scaling.yaml'])
def test_hardware_files_floor_assist_20_base_offset_kept(name):
    o = PR.controller_overrides(PR.load_params(os.path.join(CFG, name)))
    assert o['floor_assist_rc'] == 20.0 and o['takeoff_base_offset_rc'] == -20.0


def test_bridge_full_pack_default_off():
    assert DRONE_DEFAULTS['full_pack_counts'] == 0
