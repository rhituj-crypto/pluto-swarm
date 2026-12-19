"""Faults F1-F3 of the 2026-11-29 three-drone runs (live_20261129_191743 / 192208 / 193820).

F1  one drone failing its OWN checks (stale heading, outside the geofence, ...) blocked the controller for every drone.
    Now only that drone is excluded; it stays in the safety QP as an obstacle.
F2  while blocked, every drone got bare level hover RC (a climbing drone kept climbing). Now damped-hold RC.
F3  lift-off: ground effect shot the drones up at 0.5-1.3 m/s. Now a ground-effect throttle feed-forward and a
    take-off climb-speed cap.
"""
import math

import numpy as np
import pytest

from swarm_v4.controller.core import Config, Heading, Reference, State, SwarmController

T = 100.0
HW_FENCE = dict(min_xyz=(-1.152, -0.847, 0.42), max_xyz=(1.152, 0.847, 1.38))  # an earlier 3-drone site
GE = ((0.10, -70.0), (0.20, -38.0), (0.30, -12.0), (0.40, 0.0))


def scene(pos, vel=None, now=T, ref=None, ref_v=None, sigma=0.01):
    vel = vel or {}
    ref = ref or {}
    ref_v = ref_v or {}
    s, r, h = {}, {}, {}
    for d, p in pos.items():
        s[d] = State(d, np.array(p, float), np.array(vel.get(d, (0, 0, 0)), float), now + 0.03, now, sigma)
        r[d] = Reference(d, np.array(ref.get(d, p), float), np.array(ref_v.get(d, (0, 0, 0)), float), np.zeros(3),
                         now + 0.03, now)
        h[d] = Heading(0.0, now, now)
    return s, r, h


THREE = {'D1': (-0.6, 0.0, 1.0), 'D2': (0.0, 0.0, 1.0), 'D3': (0.6, 0.0, 1.0)}


# ------------------------------------------------------------------------------------------------------------- F1
def test_191743_one_stale_heading_does_not_block_the_others():
    """191743: D3's heading went stale for 0.4 s (Wi-Fi) -> HEADING_TIME_MISMATCH / STATE_OR_YAW_STALE for ALL."""
    s, r, h = scene(THREE)
    h['D3'] = Heading(0.0, T - 0.4, T - 0.4)
    out = SwarmController().step(T, s, r, h, 'TAKEOFF')
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert set(out.commands) == {'D1', 'D2'}
    assert out.excluded == {'D3': 'STATE_OR_YAW_STALE'}
    assert out.diagnostics['obstacles'] == ['D3']


def test_heading_time_mismatch_excludes_only_that_drone():
    s, r, h = scene(THREE)
    h['D2'] = Heading(0.0, T - 0.3, T)  # fresh message, old heading sample
    out = SwarmController().step(T, s, r, h)
    assert set(out.commands) == {'D1', 'D3'} and out.excluded == {'D2': 'HEADING_TIME_MISMATCH'}


def test_geofence_current_of_one_drone_does_not_block_the_others():
    """191743 LAND: D3 climbed to 2.06 m -> GEOFENCE_CURRENT D3 blocked D1 and D2 for 2.7 s."""
    pos = dict(THREE, D3=(0.6, 0.0, 2.06))
    s, r, h = scene(pos)
    out = SwarmController(Config(**HW_FENCE)).step(T, s, r, h, 'LAND')
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert set(out.commands) == {'D1', 'D2'} and out.excluded == {'D3': 'GEOFENCE_CURRENT D3'}


def test_all_drones_excluded_is_still_a_block():
    s, r, h = scene(THREE)
    for d in h:
        h[d] = Heading(0.0, T - 0.4, T - 0.4)
    out = SwarmController().step(T, s, r, h)
    assert out.status == 'BLOCKED' and out.commands == {} and out.reason == 'STATE_OR_YAW_STALE'
    assert set(out.excluded) == {'D1', 'D2', 'D3'}


def test_single_drone_flight_still_blocks_on_its_own_fault():
    s, r, h = scene({'D1': (0, 0, 1.0)})
    h['D1'] = Heading(0.0, T - 0.4, T - 0.4)
    out = SwarmController().step(T, s, r, h)
    assert out.status == 'BLOCKED' and out.reason == 'STATE_OR_YAW_STALE'


def test_excluded_drone_is_an_obstacle_for_the_others():
    """An excluded drone closing on a controlled one must still be avoided."""
    pos = {'D1': (0.0, 0.0, 1.0), 'D2': (0.55, 0.0, 1.0)}
    s, r, h = scene(pos, vel={'D2': (-0.5, 0, 0)})
    free = SwarmController().step(T, *scene({'D1': (0.0, 0.0, 1.0)}))
    assert abs(free.commands['D1'].accel[0]) < 1e-6
    h['D2'] = Heading(0.0, T - 0.4, T - 0.4)
    out = SwarmController().step(T, s, r, h)
    assert set(out.commands) == {'D1'} and 'D2' in out.excluded
    assert out.diagnostics['modified_by_safety']
    assert out.commands['D1'].accel[0] < -0.1  # pushed away from the excluded drone (-x)


def test_exclude_argument_from_the_node():
    s, r, h = scene(THREE)
    out = SwarmController().step(T, s, r, h, exclude={'D1': 'ESTIMATOR_HEALTH_STALE'})
    assert set(out.commands) == {'D2', 'D3'} and out.excluded == {'D1': 'ESTIMATOR_HEALTH_STALE'}


def test_excluded_drone_rejoins_and_keeps_its_trim():
    core = SwarmController()
    now = T
    pos = {'D1': (-0.3, 0, 1.0), 'D2': (0.3, 0, 1.0)}
    ref = {'D1': (-0.3, 0, 1.1), 'D2': (0.3, 0, 1.1)}  # 10 cm below the reference: z integrators build up
    for _ in range(50):
        now += 0.02
        assert core.step(now, *scene(pos, now=now, ref=ref)).status == 'SAFE_CANDIDATE'
    trim = core.int_v['D2'].copy()
    assert trim[2] > 0
    for _ in range(10):  # D2 excluded for 0.2 s
        now += 0.02
        s, r, h = scene(pos, now=now, ref=ref)
        h['D2'] = Heading(0.0, now - 0.4, now - 0.4)
        out = core.step(now, s, r, h)
        assert set(out.commands) == {'D1'}
    np.testing.assert_allclose(core.int_v['D2'], trim)  # trim survives the exclusion
    now += 0.02
    out = core.step(now, *scene(pos, now=now, ref=ref))
    assert out.status == 'SAFE_CANDIDATE' and set(out.commands) == {'D1', 'D2'}


def test_drone_joining_between_outer_updates_does_not_block():
    """Each take-off join used to block every drone ~0.2 s (POSITION_HOLD_UNINITIALIZED)."""
    core = SwarmController()
    now = T
    one = {'D1': (-0.3, 0, 1.0)}
    two = {'D1': (-0.3, 0, 1.0), 'D2': (0.3, 0, 0.0)}
    assert core.step(now, *scene(one, now=now), 'TAKEOFF').status == 'SAFE_CANDIDATE'  # outer update at T
    now += 0.02  # 50 Hz inner tick: no outer update due (25 Hz)
    out = core.step(now, *scene(two, now=now), 'TAKEOFF')
    assert out.status == 'SAFE_CANDIDATE', out.reason
    assert set(out.commands) == {'D1', 'D2'} and out.diagnostics['joined_between_outer_updates'] == ['D2']


# ------------------------------------------------------------------------------------------------------------- F2
def test_damped_hold_brakes_a_climbing_drone_instead_of_bare_hover():
    core = SwarmController()
    st = State('D1', np.array([0, 0, 1.2]), np.array([0, 0, 0.7]), T, T, 0.01)
    rc = core.damped_hold_rc('D1', st, Heading(0.0, T, T), T + 0.01, 'LAND')
    assert rc[3] < 1500 - 30  # -1.2*0.7 = -0.84 -> clipped to -0.5 m/s^2 = -37.5 counts
    st = State('D1', np.array([0, 0, 1.2]), np.array([0, 0, -0.7]), T, T, 0.01)
    assert core.damped_hold_rc('D1', st, Heading(0.0, T, T), T + 0.01)[3] > 1500 + 30


def test_damped_hold_uses_the_learned_trim_and_levels_without_a_heading():
    core = SwarmController()
    core.int_v['D1'] = np.array([0.0, 0.0, 0.40 / core.cfg.vel_ki[2]])  # +0.40 m/s^2 learned hover trim
    st = State('D1', np.array([0, 0, 1.0]), np.array([0.4, 0, 0]), T, T, 0.01)
    rc = core.damped_hold_rc('D1', st, Heading(0.0, T - 1.0, T - 1.0), T + 0.01)  # stale heading
    assert rc[:3] == (1500, 1500, 1500)
    assert abs(rc[3] - (1500 + 0.40 * 75)) <= 1
    rc = core.damped_hold_rc('D1', st, Heading(0.0, T, T), T + 0.01)  # fresh heading: tilt against the drift
    assert rc[1] != 1500 and rc[2] == 1500
    assert core.damped_hold_rc('D1', None, None, T)[:3] == (1500, 1500, 1500)  # no state at all: never raises


# ------------------------------------------------------------------------------------------------------------- F3
def _thr(cfg, z, phase, now=T, core=None):
    core = core or SwarmController(cfg)
    out = core.step(now, *scene({'D1': (0, 0, z)}, now=now), phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return out.commands['D1'].rc[3], out


def test_ground_effect_feed_forward_only_low_and_only_in_takeoff_phases():
    low = dict(min_xyz=(-2.78, -2.78, -0.20))  # cruise floor below 0.10 m so WAVE at 0.10 m is inside the fence
    on, off = Config(ground_effect_rc=GE, **low), Config(**low)
    for z, want in ((0.05, -70), (0.10, -70), (0.15, -54), (0.25, -25), (0.40, 0), (1.0, 0)):
        d = _thr(on, z, 'TAKEOFF')[0] - _thr(off, z, 'TAKEOFF')[0]
        assert abs(d - want) <= 1, (z, d)
    assert _thr(on, 0.10, 'WAVE')[0] == _thr(off, 0.10, 'WAVE')[0]
    assert abs(_thr(on, 0.10, 'HOLD')[0] - _thr(off, 0.10, 'HOLD')[0] + 70) <= 1
    # the commanded ACCELERATION is unchanged (plant feed-forward, not a different command)
    a_on, a_off = _thr(on, 0.10, 'TAKEOFF')[1], _thr(off, 0.10, 'TAKEOFF')[1]
    np.testing.assert_allclose(a_on.commands['D1'].accel, a_off.commands['D1'].accel)
    np.testing.assert_allclose(a_on.commands['D1'].predicted_quantized_accel,
                               a_off.commands['D1'].predicted_quantized_accel, atol=0.01)


def test_ground_effect_fades_out_in_land():
    core = SwarmController(Config(ground_effect_rc=GE))
    ref = SwarmController(Config())
    diffs = []
    for k in range(120):  # 2.4 s of LAND at 0.10 m
        now = T + 0.02 * k
        diffs.append(_thr(None, 0.10, 'LAND', now, core)[0] - _thr(None, 0.10, 'LAND', now, ref)[0])
    assert abs(diffs[0] + 70) <= 1 and abs(diffs[50] + 35) <= 2 and diffs[-1] == 0
    assert all(b >= a - 1 for a, b in zip(diffs, diffs[1:]))  # monotone fade, no step


def test_takeoff_climb_is_capped_near_the_profile_speed():
    """A drone far below its take-off reference must not sprint up (it overshot 1 m by 0.2-0.3 m)."""
    pos = {'D1': (0, 0, 0.2)}
    ref = {'D1': (0, 0, 0.9)}
    rv = {'D1': (0, 0, 0.15)}
    c = Config(vel_kp=[1.25, 1.25, 0.9], pos_kp=[2.0, 2.0, 0.55], max_accel_z=1.0)  # hardware gains
    a_take = SwarmController(c).step(T, *scene(pos, ref=ref, ref_v=rv), 'TAKEOFF').commands['D1'].accel[2]
    a_settle = SwarmController(c).step(T, *scene(pos, ref=ref, ref_v=rv), 'SETTLE').commands['D1'].accel[2]
    assert a_take < a_settle
    # setpoint capped at 0.15 + 0.15 = 0.30 m/s -> vel_kp_z * 0.30
    assert abs(a_take - c.vel_kp[2] * (0.15 + c.takeoff_vz_margin_mps)) < 0.02


def test_params_ground_effect_validation():
    import pytest
    from swarm_v4 import params as P

    P.validate({'takeoff': {'ground_effect_rc': [[0.1, -70], [0.2, -38], [0.4, 0]]}})
    for bad in ([[0.2, -38], [0.1, -70], [0.4, 0]], [[0.1, -70], [0.4, -5]], [[0.1, 40], [0.4, 0]], 'x', []):
        with pytest.raises(ValueError):
            P.validate({'takeoff': {'ground_effect_rc': bad}})
    o = P.controller_overrides({'takeoff': {'ground_effect_rc': [[0.1, -70], [0.4, 0]]}})
    assert o['ground_effect_rc'] == ((0.1, -70.0), (0.4, 0.0))
    assert math.isclose(P.takeoff({'takeoff': {'ground_effect_rc': [[0.1, -70], [0.4, 0]]}})[0], 0.30)


def test_no_height_windup_while_climbing_through_ground_effect_but_a_stuck_drone_integrates():
    """Trim wound up while rising through the zone overshoots after lift-off; a drone stuck on the floor
    (low hover fit) must still integrate or it never leaves the ground (lift-off model, 2026-11-29)."""
    def z_int(vz, z=0.2, ge=GE):
        core = SwarmController(Config(ground_effect_rc=ge))
        now = T
        for _ in range(20):
            now += 0.02
            core.step(now, *scene({'D1': (0, 0, z)}, vel={'D1': (0, 0, vz)}, now=now, ref={'D1': (0, 0, z + 0.05)},
                                  ref_v={'D1': (0, 0, 0.15)}), 'TAKEOFF')
        return core.int_v['D1'][2]

    assert z_int(0.20) == 0.0  # climbing in the zone: frozen
    assert z_int(0.0) > 0.0  # stuck in the zone: integrates
    assert z_int(0.20, z=0.6) > 0.0  # above the zone: normal
    assert z_int(0.20, ge=()) > 0.0  # feature off: old behaviour


def test_takeoff_height_integrator_winds_down_only_slowly():
    """live_20261130_000717: leaping ahead of the climb ramp wound the integrator negative -> 15 cm sag for 5 s."""
    def z_int(phase, z, ref_z):
        core = SwarmController()
        now = T
        for _ in range(20):
            now += 0.02
            core.step(now, *scene({'D1': (0, 0, z)}, now=now, ref={'D1': (0, 0, ref_z)}), phase)
        return core.int_v['D1'][2]

    # 2026-12-01: the first settle_slow_windup_s of SETTLE winds down slowly too (live_20261201_071306); ACQUIRE = full rate
    up_take, up_settle, up_full = z_int('TAKEOFF', 0.8, 0.85), z_int('SETTLE', 0.8, 0.85), z_int('ACQUIRE', 0.8, 0.85)
    down_take, down_settle = z_int('TAKEOFF', 0.85, 0.8), z_int('SETTLE', 0.85, 0.8)
    down_full = z_int('ACQUIRE', 0.85, 0.8)
    assert up_take > 0 and abs(up_take - up_full) < 1e-9 and abs(up_settle - up_full) < 1e-9  # winds up at full rate
    g = Config().takeoff_down_windup_gain
    assert down_full < 0 and abs(down_take - g * down_full) < 1e-6 and abs(down_settle - g * down_full) < 1e-6


def test_settle_winds_down_at_full_rate_after_the_slow_window():
    """The hover task holds in SETTLE for the whole hover: after settle_slow_windup_s the trim learns down normally."""
    def rate(t_from, t_to):
        core = SwarmController()
        now, vals = T, []
        while now < T + t_to:
            now += 0.02
            core.step(now, *scene({'D1': (0, 0, 0.85)}, now=now, ref={'D1': (0, 0, 0.8)}), 'SETTLE')
            if now >= T + t_from:
                vals.append(core.int_v['D1'][2])
        return (vals[-1] - vals[0]) / (t_to - t_from)

    w = Config().settle_slow_windup_s
    early, late = rate(1.0, 2.0), rate(w + 1.0, w + 2.0)
    assert early < 0 and late < 0 and late < 2.5 * early   # after the window it learns down >= ~4x faster


def test_height_trim_is_not_bled_away_while_far_below_the_target():
    """live_20261130_001250: sunk > 0.6 m below the target, the velocity setpoint hits max_vel and the shared anti-windup
    bled the height trim away -> it could not climb back. z now keeps integrating (xy unchanged)."""
    core = SwarmController(Config(max_vel=0.35, max_accel_z=1.0, pos_kp=[2.0, 2.0, 0.55], vel_kp=[1.25, 1.25, 0.9],
                                  vel_ki=[0.3, 0.3, 0.6], int_accel_limit_z=0.8))  # hardware gains
    now = T
    core.int_v['D1'] = np.array([0.0, 0.0, 0.27 / core.cfg.vel_ki[2]])
    for _ in range(50):  # 1 s, 0.7 m below the target, still sinking slowly
        now += 0.02
        out = core.step(now, *scene({'D1': (0, 0, 0.3)}, vel={'D1': (0, 0, -0.05)}, now=now,
                                    ref={'D1': (0, 0, 1.0)}), 'SETTLE')
        assert out.status == 'SAFE_CANDIDATE'
    assert core.cfg.vel_ki[2] * core.int_v['D1'][2] > 0.27  # grew, was bled toward 0 before


def test_height_trim_holds_while_z_command_is_clipped_upward():
    core = SwarmController(Config(max_accel_z=0.3))
    now = T
    core.int_v['D1'] = np.array([0.0, 0.0, 0.1])
    for _ in range(25):
        now += 0.02
        core.step(now, *scene({'D1': (0, 0, 0.5)}, vel={'D1': (0, 0, -0.3)}, now=now, ref={'D1': (0, 0, 1.0)}),
                  'SETTLE')
    assert abs(core.int_v['D1'][2] - 0.1) < 1e-9  # z clipped in the direction of the error: held, neither grown nor bled


# ---- 2026-11-30: asymmetric vertical limit (more authority to cut thrust than to add it) ----------------------------
def _z_cmd(core, z, vz, z_ref, phase='SETTLE'):
    now = T + 0.02
    out = core.step(now, *scene({'D1': (0, 0, z)}, vel={'D1': (0, 0, vz)}, now=now, ref={'D1': (0, 0, z_ref)}), phase)
    assert out.status == 'SAFE_CANDIDATE', out.reason
    return float(out.commands['D1'].accel[2]), out.commands['D1'].rc[3]


def test_downward_limit_lets_the_controller_brake_harder_than_it_can_climb():
    gains = dict(max_accel_z=1.0, pos_kp=[2.0, 2.0, 0.55], vel_kp=[1.25, 1.25, 0.9])
    sym = SwarmController(Config(**gains))
    asym = SwarmController(Config(max_accel_z_down=1.6, **gains))
    # far above the target and climbing fast: the symmetric controller is pinned at -1.0, the new one goes to -1.6
    a_sym, thr_sym = _z_cmd(sym, z=1.30, vz=2.0, z_ref=1.0)
    a_asym, thr_asym = _z_cmd(asym, z=1.30, vz=2.0, z_ref=1.0)
    assert a_sym == pytest.approx(-1.0, abs=0.03) and a_asym == pytest.approx(-1.6, abs=0.03)
    assert thr_sym - thr_asym >= 40                        # ~45 more counts of throttle cut
    # far below and sinking: the upward limit is unchanged
    up_sym, thr_up_sym = _z_cmd(SwarmController(Config(**gains)), z=0.7, vz=-2.0, z_ref=1.0)
    up_asym, thr_up_asym = _z_cmd(SwarmController(Config(max_accel_z_down=1.6, **gains)), z=0.7, vz=-2.0, z_ref=1.0)
    assert up_sym == pytest.approx(1.0, abs=0.03) and up_asym == pytest.approx(1.0, abs=0.03)
    assert thr_up_sym == thr_up_asym


def test_without_a_downward_limit_the_controller_stays_symmetric():
    core = SwarmController(Config(max_accel_z=0.8))
    assert core.safety.z_limits() == (-0.8, 0.8)
    assert SwarmController(Config(max_accel_z=0.8, max_accel_z_down=1.6)).safety.z_limits() == (-1.6, 0.8)


def test_params_carry_the_downward_limit_to_the_controller():
    from swarm_v4 import params as P
    p = {'flight': {'max_accel_z_mps2': 1.0, 'max_accel_z_down_mps2': 1.6}}
    P.validate(p)
    assert P.controller_overrides(p)['max_accel_z_down'] == 1.6
    with pytest.raises(ValueError):
        P.validate({'flight': {'max_accel_z_down_mps2': -1.0}})
