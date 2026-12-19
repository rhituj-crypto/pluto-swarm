"""2026-12-03 (tag lift4, on request): faster climb out of a stuck lift-off without the overshoot after it.

1. adaptive floor push   (floor_push_max_rc / floor_push_rate_rc_s)
2. floor assist re-arm   (floor_assist_rearm_below_m)
3. ground-effect fold    (ground_effect_fold)
4. full-rate down-windup (takeoff_full_down_windup_above_m)
All default off in Config (simulator unchanged); ON in mission.yaml.
"""
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')
GE = ((0.10, -30.0), (0.25, -15.0), (0.40, 0.0))


def step(c, now, phase, z, vz=0.0, ref_z=0.7):
    s = {'D1': State('D1', np.array([0.0, 0.0, z]), np.array([0.0, 0.0, vz]), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0.0, 0.0, ref_z]), np.zeros(3), np.zeros(3), now + 0.03, now)}
    return c.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)


def C(**kw):
    kw.setdefault('int_accel_limit_z', 0.8)        # flight value (mission.yaml); Config default 0.3 = 22.5 counts
    return Config(**kw)


def iz_rc(k):
    c = k.cfg
    return float(k.int_v['D1'][2]) * c.rc_per_mps2_thrust * c.vel_ki[2]


# ------------------------------------------------------------------ defaults / params
def test_all_off_by_default():
    c = Config()
    assert c.floor_push_max_rc == 0.0 and c.floor_assist_rearm_below_m == 0.0
    assert c.ground_effect_fold is False and c.takeoff_full_down_windup_above_m == 0.0


def test_mission_yaml_turns_them_on():
    o = PR.controller_overrides(PR.load_params(os.path.join(CFG, 'mission.yaml')))
    assert o['floor_push_max_rc'] == 80.0 and o['floor_push_rate_rc_s'] == 40.0
    assert o['floor_assist_rearm_below_m'] == 0.10 and o['ground_effect_fold'] is True
    assert o['takeoff_full_down_windup_above_m'] == 0.05
    Config(**o)


@pytest.mark.parametrize('key,val', [('floor_push_max_rc', 200), ('floor_push_rate_rc_s', 0),
                                     ('floor_assist_rearm_below_m', 0.5), ('full_down_windup_above_m', -0.1),
                                     ('ground_effect_fold', 1)])
def test_bad_values_rejected(tmp_path, key, val):
    p = tmp_path / 'p.yaml'
    p.write_text(f'base: {os.path.join(CFG, "mission.yaml")}\ntakeoff:\n  {key}: {val}\n')
    with pytest.raises(ValueError):
        PR.load_params(str(p))


# ------------------------------------------------------------------ 1. adaptive floor push
def fp(k, seq, dt=0.1, ref=0.6):
    return [round(k.floor_push_rc('D1', z, ph, i * dt, ref_z=ref), 2) for i, (z, ph) in enumerate(seq)]


def test_floor_push_grows_after_the_delay_and_caps():
    k = SwarmController(Config(floor_push_max_rc=80.0))
    out = fp(k, [(0.03, 'TAKEOFF')] * 40)
    assert out[5] == 0.0                         # 0.5 s delay
    assert out[15] == pytest.approx(40.0)        # +40/s after it
    assert out[25] == 80.0 and out[39] == 80.0   # capped


def test_floor_push_fades_once_off_the_floor_and_not_when_ref_is_low():
    k = SwarmController(Config(floor_push_max_rc=80.0))
    out = fp(k, [(0.03, 'TAKEOFF')] * 26 + [(0.20, 'TAKEOFF')] * 6)
    assert out[25] == 80.0
    assert out[26] == pytest.approx(64.0) and out[30] == 0.0      # 0.5 s fade
    k2 = SwarmController(Config(floor_push_max_rc=80.0))
    assert max(fp(k2, [(0.03, 'TAKEOFF')] * 30, ref=0.10)) == 0.0   # ramp still near the drone: not stuck


def test_floor_push_hop_keeps_the_timer_and_land_or_acquire_fade_it():
    k = SwarmController(Config(floor_push_max_rc=80.0))
    seq = [(0.03, 'TAKEOFF')] * 4 + [(0.20, 'TAKEOFF')] + [(0.03, 'TAKEOFF')] * 3
    out = fp(k, seq)
    assert out[7] > 0.0                          # hop to 0.20 did not restart the 0.5 s delay
    out2 = fp(SwarmController(Config(floor_push_max_rc=80.0)), [(0.03, 'TAKEOFF')] * 20 + [(0.03, 'LAND')] * 6)
    assert out2[19] > 0 and out2[25] == 0.0


def test_normal_liftoff_never_gets_the_push():
    # drone follows the ramp (0.05 m behind) from the start: gap < 0.15 -> never stuck
    k = SwarmController(Config(floor_push_max_rc=80.0))
    out = [k.floor_push_rc('D1', max(0.0, 0.5 * 0.12 * (i * 0.04) ** 2 - 0.05), 'TAKEOFF', i * 0.04,
                           ref_z=0.5 * 0.12 * (i * 0.04) ** 2) for i in range(100)]
    assert max(out) == 0.0


def test_floor_push_reaches_the_throttle_and_relift_counts_against_it():
    a = SwarmController(Config())
    b = SwarmController(Config(floor_push_max_rc=80.0))
    for k in range(40):                           # 1.6 s on the floor, 25 Hz
        ta = step(a, 100.0 + 0.04 * k, 'TAKEOFF', 0.05, ref_z=0.6)
        tb = step(b, 100.0 + 0.04 * k, 'TAKEOFF', 0.05, ref_z=0.6)
    pb = tb.diagnostics['floor_push_rc']['D1']
    assert pb == pytest.approx(40 * (1.56 - 0.5), abs=2)
    assert tb.commands['D1'].rc[3] - ta.commands['D1'].rc[3] == pytest.approx(pb, abs=2)
    c = SwarmController(Config(floor_push_max_rc=80.0, relift_push_rc=40.0))
    for k in range(80):                           # 3.2 s: relift (stuck 2 s) on, floor push at 80
        tc = step(c, 100.0 + 0.04 * k, 'TAKEOFF', 0.05, ref_z=0.6)
    assert tc.diagnostics['relift_rc']['D1'] == 40.0
    assert tc.diagnostics['floor_push_rc']['D1'] == pytest.approx(40.0, abs=1)   # 80 total, not 120


# ------------------------------------------------------------------ 2. floor assist re-arm
def fa(k, seq, dt=0.1):
    return [round(k.floor_assist_rc('D1', z, ph, i * dt), 2) for i, (z, ph) in enumerate(seq)]


def test_floor_assist_rearms_after_a_fall_back():
    seq = [(0.05, 'TAKEOFF'), (0.25, 'TAKEOFF')] + [(0.30, 'TAKEOFF')] * 6 + [(0.08, 'TAKEOFF'), (0.15, 'TAKEOFF')]
    old = fa(SwarmController(Config(floor_assist_rc=20.0)), seq)
    new = fa(SwarmController(Config(floor_assist_rc=20.0, floor_assist_rearm_below_m=0.10)), seq)
    assert old[8] == 0.0 and new[8] == 20.0 and new[9] == 20.0
    assert new[7] == 0.0                          # faded out above, as before
    # 0.15 m (above 0.10) after lifting does not re-arm
    seq2 = [(0.05, 'TAKEOFF'), (0.25, 'TAKEOFF')] + [(0.30, 'TAKEOFF')] * 6 + [(0.15, 'TAKEOFF')]
    assert fa(SwarmController(Config(floor_assist_rc=20.0, floor_assist_rearm_below_m=0.10)), seq2)[8] == 0.0


# ------------------------------------------------------------------ 3. ground-effect fold
def climb(k, z_from, z_to, n=20, t0=100.0, ref=0.7):
    for i in range(n + 1):
        z = z_from + (z_to - z_from) * i / n
        step(k, t0 + 0.04 * i, 'TAKEOFF', z, vz=0.0, ref_z=ref)   # vz 0: the F3 climb freeze stays out of the test
    return t0 + 0.04 * n


def test_fold_takes_floor_trim_out_on_climb_out():
    k = SwarmController(C(ground_effect_rc=GE, ground_effect_fold=True))
    step(k, 99.96, 'TAKEOFF', 0.05, ref_z=0.05)
    k.int_v['D1'] = np.array([0.0, 0.0, 50.0 / (k.cfg.rc_per_mps2_thrust * k.cfg.vel_ki[2])])   # +50 counts trim
    before = iz_rc(k)
    climb(k, 0.10, 0.40, ref=0.40)
    # table went -30 -> 0 (+30): 30 counts folded out (plus the tiny normal integration at zero error)
    assert before - iz_rc(k) == pytest.approx(30.0, abs=3)
    assert k.ge_fold['D1']['folded'] == pytest.approx(30.0, abs=0.01)


def test_fold_never_from_zero_or_negative_trim_and_is_given_back():
    k = SwarmController(C(ground_effect_rc=GE, ground_effect_fold=True))
    step(k, 99.96, 'TAKEOFF', 0.10, ref_z=0.10)
    k.int_v['D1'] = np.array([0.0, 0.0, 10.0 / (k.cfg.rc_per_mps2_thrust * k.cfg.vel_ki[2])])   # +10 only
    t = climb(k, 0.10, 0.40, ref=0.40)
    folded = k.ge_fold['D1']['folded']
    # only what the integrator held is folded (10 + what it learned on the way up), never below 0
    assert iz_rc(k) == pytest.approx(0.0, abs=0.5) and 10.0 <= folded < 20.0
    climb(k, 0.40, 0.10, t0=t + 0.04, ref=0.10)        # sinks back: the folded counts come back
    assert iz_rc(k) == pytest.approx(folded, abs=2) and k.ge_fold['D1']['folded'] == pytest.approx(0.0, abs=0.01)


def test_fold_off_or_outside_takeoff_settle_changes_nothing():
    for cfg, ph in ((C(ground_effect_rc=GE), 'TAKEOFF'),
                    (C(ground_effect_rc=GE, ground_effect_fold=True), 'ACQUIRE')):
        k = SwarmController(cfg)
        step(k, 99.96, ph, 0.10, ref_z=0.10)
        k.int_v['D1'] = np.array([0.0, 0.0, 50.0 / (k.cfg.rc_per_mps2_thrust * k.cfg.vel_ki[2])])
        for i in range(21):
            z = 0.10 + 0.30 * i / 20
            step(k, 100.0 + 0.04 * i, ph, z, ref_z=z)
        assert iz_rc(k) == pytest.approx(50.0, abs=2)


# ------------------------------------------------------------------ 4. full-rate down-windup
def wind(cfg, z, vz, ref=0.70, n=25):
    k = SwarmController(cfg)
    step(k, 99.96, 'TAKEOFF', z, vz, ref_z=ref)
    k.int_v['D1'] = np.array([0.0, 0.0, 40.0 / (k.cfg.rc_per_mps2_thrust * k.cfg.vel_ki[2])])
    for i in range(n):
        step(k, 100.0 + 0.04 * i, 'TAKEOFF', z, vz, ref_z=ref)
    return 40.0 - iz_rc(k)


def test_full_down_windup_only_above_target_and_climbing():
    slow = wind(C(), 0.85, 0.2)
    fast = wind(C(takeoff_full_down_windup_above_m=0.05), 0.85, 0.2)
    assert fast == pytest.approx(4 * slow, rel=0.05) and fast > 0
    # above the target but already coming down: slow rate as before
    assert wind(C(takeoff_full_down_windup_above_m=0.05), 0.85, -0.05) == pytest.approx(
        wind(C(), 0.85, -0.05), rel=0.02)
    # only 0.03 m above (inside the 0.05 band): slow rate
    assert wind(C(takeoff_full_down_windup_above_m=0.05), 0.73, 0.2) == pytest.approx(
        wind(C(), 0.73, 0.2), rel=0.02)


# ------------------------------------------------------------------ 2026-12-04 tag pushA: floor push through the GE band
def test_mission_yaml_floor_push_reaches_0_45_after_0_3_s():
    o = PR.controller_overrides(PR.load_params(os.path.join(CFG, 'mission.yaml')))
    assert o['floor_push_below_m'] == 0.45 and o['floor_push_delay_s'] == 0.3


def test_floor_push_helps_a_drone_stuck_at_0_3_m_and_fades_once_it_catches_up():
    k = SwarmController(Config(floor_push_max_rc=80.0, floor_push_below_m=0.45, floor_push_delay_s=0.3))
    out = fp(k, [(0.30, 'TAKEOFF')] * 20, ref=0.70)                 # stuck 0.40 m below its climb, in the GE band
    assert out[2] == 0.0 and out[3] == 0.0                          # 0.3 s delay
    assert out[13] == pytest.approx(40.0, abs=0.5)                  # +40/s after it
    k2 = SwarmController(Config(floor_push_max_rc=80.0, floor_push_below_m=0.45, floor_push_delay_s=0.3))
    seq = [(0.30, 'TAKEOFF')] * 15 + [(0.50, 'TAKEOFF')] * 6         # climbs above 0.45 m
    out2 = fp(k2, seq, ref=0.70)
    assert out2[14] > 0 and out2[20] == 0.0                         # faded within 0.5 s
    k3 = SwarmController(Config(floor_push_max_rc=80.0, floor_push_below_m=0.45, floor_push_delay_s=0.3))
    assert max(fp(k3, [(0.30, 'TAKEOFF')] * 20, ref=0.40)) == 0.0   # only 0.10 m behind: not stuck, no push


def test_old_defaults_unchanged_without_the_yaml_keys():
    c = Config()
    assert (c.floor_push_below_m, c.floor_push_delay_s) == (0.15, 0.5)


@pytest.mark.parametrize('text', ['floor_push_below_m: 0.9', 'floor_push_delay_s: -1'])
def test_bad_floor_push_values_refused(tmp_path, text):
    p = tmp_path / 'p.yaml'
    p.write_text(f'base: {os.path.join(CFG, "mission.yaml")}\ntakeoff:\n  {text}\n')
    with pytest.raises(ValueError):
        PR.load_params(str(p))
