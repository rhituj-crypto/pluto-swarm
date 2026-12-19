"""2026-12-01 lift-off fixes (marker 1 leapt to 1.05-1.50 m, live_20261201_0722..0732).

F1: hover-line voltage follows the Pluto's post-arm battery jump (bridge_core.LineVoltage).
F2: take-off throttle base offset in TAKEOFF + first seconds of SETTLE, faded out bumplessly (controller core).
"""
import os

import numpy as np
import pytest

from swarm_v4 import params as PR
from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController
from swarm_v4.hardware.bridge_core import LineVoltage
from swarm_v4.hardware.config import load_hardware_config

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')
TEL = {'liftoff_v_jump_per_cell': 0.05, 'post_arm_fast_s': 6.0, 'post_arm_tau_s': 0.5}
DT = 0.05   # 20 Hz telemetry


# ---------------------------------------------------------------------------------------------------------------- F1
def run(lv, readings, armed_from):
    """readings: list of (t, raw V). Returns {t: line voltage}."""
    out = {}
    for t, v in readings:
        out[round(t, 2)] = lv.update('D1', v, t >= armed_from, t)
    return out


def test_disarmed_line_voltage_includes_the_expected_jump():
    lv = LineVoltage(TEL, DT)
    assert lv.update('D1', 3.88, False, 0.0) == pytest.approx(3.93)


def test_after_arming_it_never_uses_less_than_arming_reading_plus_jump_and_follows_a_big_jump_fast():
    # live_20261201_073223: 3.879 at arming, 3.93 after 0.7 s, 3.97 after 1.2 s, 4.00 after 2.8 s
    def raw(t):
        return 3.879 if t < 10.7 else float(np.interp(t - 10.0, [0.7, 1.2, 1.65, 2.8], [3.928, 3.969, 3.993, 4.006]))
    lv = LineVoltage(TEL, DT)
    out = run(lv, [(t, raw(t)) for t in np.arange(0.0, 20.0, DT)], armed_from=10.0)
    assert out[10.5] >= 3.879 + 0.05 - 1e-3                    # not the low pre-arm reading during lift-off
    assert out[12.8] == pytest.approx(4.006, abs=0.015)          # follows the jump within ~1 s (tau 0.5 s)
    old = LineVoltage({'liftoff_v_jump_per_cell': 0.0, 'post_arm_fast_s': 0.0, 'post_arm_tau_s': 0.5}, DT)
    out_old = run(old, [(t, raw(t)) for t in np.arange(0.0, 20.0, DT)], armed_from=10.0)
    assert out_old[12.8] < 3.95                                  # the old 3 s smoothing still lagged by > 0.05 V


def test_small_jump_keeps_the_assumed_jump_during_the_window_then_settles_on_the_reading():
    lv = LineVoltage(TEL, DT)
    out = run(lv, [(t, 3.90 if t < 10.5 else 3.92) for t in np.arange(0.0, 40.0, DT)], armed_from=10.0)
    assert out[14.0] == pytest.approx(3.95, abs=0.005)           # max(3.92, 3.90 + 0.05)
    assert out[39.9] == pytest.approx(3.92, abs=0.005)           # after the window: the real reading (slow)


def test_hardware_configs_get_the_f1_defaults():
    t = load_hardware_config(os.path.join(CFG, 'hardware.yaml'))['telemetry']
    assert (t['liftoff_v_jump_per_cell'], t['post_arm_fast_s'], t['post_arm_tau_s']) == (0.05, 6.0, 0.5)


# ---------------------------------------------------------------------------------------------------------------- F2
def step(core, now, phase, z=0.7, ref_z=0.7):
    s = {'D1': State('D1', np.array([0.0, 0.0, z]), np.zeros(3), now + 0.03, now, 0.01)}
    r = {'D1': Reference('D1', np.array([0.0, 0.0, ref_z]), np.zeros(3), np.zeros(3), now + 0.03, now)}
    out = core.step(now, s, r, {'D1': Heading(0.0, now, now)}, phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return out.commands['D1'].rc[3]


def test_simulator_default_has_no_base_offset():
    core = SwarmController(Config())
    assert Config().takeoff_base_offset_rc == 0.0 and core.takeoff_base_offset('TAKEOFF', 100.0) == 0.0


def test_flight_config_sets_minus_20():
    p = PR.load_params(os.path.join(CFG, 'mission.yaml'))
    assert Config(**PR.controller_overrides(p)).takeoff_base_offset_rc == -20.0


def test_offset_schedule_takeoff_hold_fade():
    core = SwarmController(Config(takeoff_base_offset_rc=-20.0))
    assert core.takeoff_base_offset('TAKEOFF', 100.0) == -20.0
    core.settle_t0 = 100.0
    assert core.takeoff_base_offset('SETTLE', 101.0) == -20.0
    assert core.takeoff_base_offset('SETTLE', 104.5) == pytest.approx(-10.0)
    assert core.takeoff_base_offset('SETTLE', 107.0) == 0.0
    for ph in ('ACQUIRE', 'WAVE', 'HOLD', 'LAND'):
        assert core.takeoff_base_offset(ph, 101.0) == 0.0


def test_lift_off_throttle_is_lower_by_the_offset():
    a = step(SwarmController(Config()), 100.0, 'TAKEOFF', z=0.02, ref_z=0.02)
    b = step(SwarmController(Config(takeoff_base_offset_rc=-20.0)), 100.0, 'TAKEOFF', z=0.02, ref_z=0.02)
    assert a - b == pytest.approx(20, abs=1)


def test_fade_out_and_phase_change_do_not_jump_the_throttle():
    core = SwarmController(Config(takeoff_base_offset_rc=-20.0, takeoff_az_smoothing_s=0.0))
    now, thr = 100.0, []
    for _ in range(100):                        # 2 s TAKEOFF, drone exactly on its reference
        thr.append(step(core, now, 'TAKEOFF')); now += 0.02
    for _ in range(400):                        # 8 s SETTLE: hold 3 s, fade 3 s
        thr.append(step(core, now, 'SETTLE')); now += 0.02
    for _ in range(50):
        thr.append(step(core, now, 'ACQUIRE')); now += 0.02
    assert max(abs(np.diff(thr))) <= 1          # bumpless: the step went into the integrator


# ------------------------------------------------------------------------------------- per-drone lift-off boost
from swarm_v4.hardware.bridge_core import LiftoffBoost


def test_boost_only_after_first_flying_command_then_hold_fade_and_reset_on_disarm():
    b = LiftoffBoost({'D1': {'liftoff_boost_counts': 40, 'liftoff_boost_s': 3.0, 'liftoff_boost_fade_s': 3.0},
                      'D2': {}})
    assert b.counts('D1', 1000, True, 0.0) == 0          # armed, idle: nothing yet
    assert b.counts('D1', 1540, True, 1.0) == 40         # first flying command starts it
    assert b.counts('D1', 1540, True, 3.9) == 40
    assert b.counts('D1', 1540, True, 5.5) == 20         # half-way through the fade
    assert b.counts('D1', 1540, True, 7.1) == 0
    assert b.counts('D1', 1540, False, 8.0) == 0         # disarm resets
    assert b.counts('D1', 1540, True, 9.0) == 40         # next lift-off boosted again
    assert b.counts('D2', 1540, True, 1.0) == 0          # other drones untouched


def test_no_drone_has_a_boost_in_the_configs():
    # 2026-12-01 14h: boost OFF for markers 2 and 0 (its fade caused sinks); lines refit instead
    for d, e in load_hardware_config(os.path.join(CFG, 'hardware.yaml'))['drones'].items():
        assert e['liftoff_boost_counts'] == 0, d
