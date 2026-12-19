"""Take-off throttle smoothing: a bouncing camera height must not jerk the throttle in TAKEOFF / SETTLE."""
import numpy as np
import pytest

from swarm_v4 import params as P
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController

T = 100.0
GAINS = dict(max_accel_z=1.0, max_accel_z_down=1.6, pos_kp=[2.0, 2.0, 0.55], vel_kp=[1.25, 1.25, 0.9],
             vel_kd=[0.2, 0.2, 0.4])


def _step(core, now, z, vz, phase):
    s = {'D1': State('D1', np.array([0, 0, z], float), np.array([0, 0, vz], float), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0, 0, 0.6]), np.array([0, 0, 0.15]), np.zeros(3), now + 0.03, now)}
    out = core.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return float(out.commands['D1'].accel[2])


def _bounce(smoothing, phase):
    """Steady climb, then one estimate bounce (vz +0.15 -> +0.60): how far does the z command move in 1 tick?"""
    core = SwarmController(Config(takeoff_az_smoothing_s=smoothing, **GAINS))
    now = T
    for _ in range(40):
        a0 = _step(core, now, 0.5, 0.15, phase)
        now += 0.02
    a1 = _step(core, now, 0.5, 0.60, phase)
    return a0, a1, core, now


def test_bounce_moves_the_takeoff_command_much_less():
    a0, a1, _, _ = _bounce(0.0, 'TAKEOFF')
    b0, b1, _, _ = _bounce(0.2, 'TAKEOFF')
    assert a0 == pytest.approx(b0, abs=0.02)                 # same steady command
    assert abs(a1 - a0) > 0.3                                 # unsmoothed: > ~22 counts in one 20 ms tick
    assert abs(b1 - b0) < 0.15 * abs(a1 - a0)                # smoothed: ~10 % of that


def test_a_lasting_change_still_gets_through_within_half_a_second():
    core = SwarmController(Config(takeoff_az_smoothing_s=0.2, **GAINS))
    raw = SwarmController(Config(**GAINS))
    now = T
    for _ in range(40):
        _step(core, now, 0.5, 0.15, 'TAKEOFF'); _step(raw, now, 0.5, 0.15, 'TAKEOFF')
        now += 0.02
    for _ in range(25):                                       # drone really climbing too fast for 0.5 s
        a = _step(core, now, 0.5, 0.60, 'TAKEOFF'); a_raw = _step(raw, now, 0.5, 0.60, 'TAKEOFF')
        now += 0.02
    assert a < 0 and abs(a - a_raw) < 0.15 * abs(a_raw) + 0.05


def test_no_smoothing_outside_takeoff_and_settle():
    a0, a1, _, _ = _bounce(0.0, 'WAVE')
    b0, b1, _, _ = _bounce(0.2, 'WAVE')
    assert a1 - a0 == pytest.approx(b1 - b0, abs=1e-6)


def _bounce_after(smoothing, phase, settle_s):
    """Same bounce, but after `settle_s` seconds in the phase."""
    core = SwarmController(Config(takeoff_az_smoothing_s=smoothing, **GAINS))
    now = T
    while now < T + settle_s:
        a0 = _step(core, now, 0.5, 0.15, phase)
        now += 0.02
    return a0, _step(core, now, 0.5, 0.60, phase)


def test_settle_smoothing_only_in_the_first_seconds():
    """2026-12-01: the hover task holds in SETTLE for the whole hover; the 0.2 s smoothing stays only for the first
    settle_az_smoothing_window_s (live_20261201_072348 / 072518: +-0.1-0.2 m height swings with the extra lag)."""
    w = Config().settle_az_smoothing_window_s
    a0, a1 = _bounce_after(0.0, 'SETTLE', 1.0)
    b0, b1 = _bounce_after(0.2, 'SETTLE', 1.0)
    assert abs(b1 - b0) < 0.15 * abs(a1 - a0)                # early SETTLE: still smoothed
    c0, c1 = _bounce_after(0.0, 'SETTLE', w + 1.0)
    d0, d1 = _bounce_after(0.2, 'SETTLE', w + 1.0)
    assert d1 - d0 == pytest.approx(c1 - c0, abs=1e-6)        # later SETTLE (hover): not smoothed
    e0, e1 = _bounce_after(0.2, 'TAKEOFF', w + 1.0)
    assert abs(e1 - e0) < 0.15 * abs(c1 - c0)                # TAKEOFF: always smoothed


def test_site_file_turns_it_on_and_params_validate():
    from pathlib import Path
    cfg = Path(__file__).resolve().parents[2] / 'src' / 'swarm_v4' / 'config' / 'mission.yaml'
    assert P.controller_overrides(P.load_params(cfg))['takeoff_az_smoothing_s'] == 0.20
    with pytest.raises(ValueError):
        P.validate({'takeoff': {'command_smoothing_s': 0.9}})
