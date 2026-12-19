"""v5 safety supervisor: per-drone isolation, fallback RC, identity swap, link loss, watchdogs.

Every test drives FaultSupervisor directly (no simulator): estimates are SimpleNamespace objects, as in
test_supervisor.py. The audit scenario each test covers is named in its docstring.
"""
from types import SimpleNamespace as NS
import math

import numpy as np
import pytest

from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput

IDS = ['D1', 'D2', 'D3', 'D4']
POS = {'D1': (-1.0, -1.0, 1.0), 'D2': (1.0, -1.0, 1.0), 'D3': (-1.0, 1.0, 1.0), 'D4': (1.0, 1.0, 1.0)}
DT = 0.02


def est(pos, status='TRACKING', sig=0.01, vel=(0, 0, 0)):
    return NS(position=np.array(pos, float), velocity=np.array(vel, float), pos_sigma=np.full(3, sig), status=status)


def nominal_estimates():
    return {d: est(POS[d]) for d in IDS}


def step(sup, t, e=None, last=None, **kw):
    e = nominal_estimates() if e is None else e
    last = {d: t for d in IDS} if last is None else last
    kw.setdefault('armed', {d: True for d in IDS})
    return sup.update(SupervisorInput(t=t, phase=kw.pop('phase', 'WAVE'), estimates=e, last_detection_t=last, **kw))


def run(sup, t0, secs, mk, **kw):
    """mk(t) -> (estimates, last_detection, extra kwargs)."""
    t, dec = t0, None
    for _ in range(int(round(secs / DT))):
        t += DT
        e, last, extra = mk(t)
        dec = step(sup, t, e, last, **{**kw, **extra})
    return dec, t


def nominal(t):
    return nominal_estimates(), {d: t for d in IDS}, {}


# ---------------------------------------------------------------------------------------------- per-drone isolation
def test_lost_drone_is_removed_from_the_controller_and_the_others_keep_closed_loop():
    """Audit 'survivors never land': one LOST drone used to block the controller for every drone."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def mk(t):
        e, last, x = nominal(t)
        e['D3'] = est(POS['D3'], status='LOST', sig=0.4)
        last['D3'] = 1.0
        return e, last, x

    dec, _ = run(sup, 1.0, 2.0, mk)
    assert 'D3' not in dec.ctrl_ids
    assert set(dec.ctrl_ids) == {'D1', 'D2', 'D4'}
    assert dec.authority['D3'] == 'FALLBACK' and 'D3' in dec.fallback_rc
    roll, pitch, yaw, thr = dec.fallback_rc['D3']
    assert yaw == 1500 and abs(roll - 1500) <= 70 and abs(pitch - 1500) <= 70  # level-ish, bounded tilt
    assert dec.swarm_mode == 'LAND'  # n = 4: fewer than 4 flying -> the swarm lands (configurable policy)
    for d in ('D1', 'D2', 'D4'):
        assert d in dec.overrides and dec.authority[d] == 'CLOSED_LOOP'


def test_degraded_drone_goes_to_fallback_hold_and_returns_with_hysteresis():
    """Short occlusion: DEGRADED used to block everyone; now that drone alone is held by fallback RC."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def degraded(t):
        e, last, x = nominal(t)
        e['D2'] = est(POS['D2'], status='DEGRADED', sig=0.05)
        return e, last, x

    dec, t = run(sup, 1.0, 0.5, degraded)
    assert dec.authority['D2'] == 'FALLBACK' and dec.actions['D2'] == 'FALLBACK_HOLD'
    assert 'D2' not in dec.ctrl_ids and dec.swarm_mode == 'HOLD'
    dec = step(sup, t + DT)  # usable again, but hysteresis keeps it out for fallback_exit_s
    assert dec.authority['D2'] == 'FALLBACK'
    dec, _ = run(sup, t + DT, 0.6, nominal)
    assert dec.authority['D2'] == 'CLOSED_LOOP' and 'D2' in dec.ctrl_ids
    assert any(f.kind == 'BACK_TO_CLOSED_LOOP' and f.drone == 'D2' for f in sup.faults)


def test_missing_or_non_finite_estimate_never_crashes_and_is_lost():
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 0.5, nominal)
    e = nominal_estimates()
    del e['D1']
    e['D2'] = est((math.nan, 0.0, 1.0))
    dec = step(sup, 0.52, e)
    assert dec.authority['D1'] == 'FALLBACK' and dec.authority['D2'] == 'FALLBACK'
    assert not any(f.kind == 'SUPERVISOR_INTERNAL_ERROR' for f in sup.faults)


def test_internal_error_lands_everyone_instead_of_raising(monkeypatch):
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 0.5, nominal)

    def boom(*a, **k):
        raise RuntimeError('injected')

    monkeypatch.setattr(sup, '_integrity', boom)
    dec = step(sup, 0.6)
    assert dec.swarm_mode == 'LAND' and set(dec.ctrl_ids) == set(IDS)
    assert all(dec.overrides[d][1][2] < 0 for d in IDS)  # descending references
    assert any(f.kind == 'SUPERVISOR_INTERNAL_ERROR' for f in sup.faults)


# ---------------------------------------------------------------------------------------------- crash / tilt / flyaway
def test_crashed_drone_on_the_ground_is_disarmed():
    """Audit: a drone that crashed stayed ARMED on the ground (props spinning) for 120 s."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal, baro={d: (0.5, POS[d][2] + 0.2) for d in IDS})

    def crashed(t):
        e, last, x = nominal(t)
        e['D3'] = est((-1.0, 1.0, 0.02), status='LOST', sig=0.3)
        last['D3'] = 1.0
        att = {d: (0.0, 0.0) for d in IDS}
        att['D3'] = (math.radians(50), 0.0)  # below the 60 deg in-air kill: only the ground rule can catch it
        baro = {d: (t, POS[d][2] + 0.2) for d in IDS}
        baro['D3'] = (t, 0.02 + 0.2)  # its own baro: on the floor
        return e, last, {'attitude': att, 'baro': baro}

    dec, _ = run(sup, 1.0, 0.8, crashed)
    assert dec.disarm == {'D3'}
    assert any(f.kind == 'CRASHED_ON_GROUND' for f in sup.faults)


def test_transient_tilt_kick_is_not_a_motor_kill_but_tumbling_is():
    """Audit: a 63 deg kick disarmed the drone in the air (4.2 m/s crash). Kill now needs a sustained tumble."""
    sup = FaultSupervisor(IDS)

    def kick(t):
        e, last, x = nominal(t)
        att = {d: (0.0, 0.0) for d in IDS}
        if t < 0.2:
            att['D4'] = (math.radians(63), 0.0)
        return e, last, {'attitude': att}

    dec, _ = run(sup, 0.0, 1.0, kick)
    assert not dec.disarm
    sup2 = FaultSupervisor(IDS)

    def tumble(t):
        e, last, x = nominal(t)
        att = {d: (0.0, 0.0) for d in IDS}
        att['D4'] = (math.radians(70), 0.0)
        return e, last, {'attitude': att}

    dec, _ = run(sup2, 0.0, 0.5, tumble)
    assert dec.disarm == {'D4'}


def test_tilt_warning_holds_the_swarm_and_clears_the_airspace_around_that_drone():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e, last, x = nominal(t)
        att = {d: (0.0, 0.0) for d in IDS}
        att['D2'] = (math.radians(30), 0.0)
        return e, last, {'attitude': att}

    dec, _ = run(sup, 0.0, 0.2, mk)
    assert dec.swarm_mode == 'HOLD' and any(f.kind == 'TILT_WARNING' for f in sup.faults)


def test_single_bad_estimate_outside_the_fence_does_not_kill_a_motor():
    """One glitchy estimate (outlier / identity confusion) must never disarm a healthy drone."""
    sup = FaultSupervisor(IDS)

    def mk(t):
        e, last, x = nominal(t)
        if 0.50 <= t < 0.56:
            e['D1'] = est((4.5, -1.0, 1.0))
        return e, last, x

    dec, _ = run(sup, 0.0, 1.0, mk)
    assert not dec.disarm


def test_external_disarm_is_respected_and_leaves_a_fall_column():
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 0.5, nominal)
    dec = step(sup, 0.52, armed={**{d: True for d in IDS}, 'D2': False})
    assert sup.mode['D2'] == 'DISARMED' and 'D2' in dec.keepout
    assert any(f.kind == 'EXTERNAL_DISARM' for f in sup.faults)


# ---------------------------------------------------------------------------------------------- identity
def test_mid_flight_identity_swap_is_re_mapped_and_the_swarm_lands_controlled():
    """Audit: D1/D2 marker swap -> resumed with swapped IDs, both flew away and were killed in the air."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def swapped(t):
        e, last, x = nominal(t)
        e['D1'], e['D2'] = est(POS['D2']), est(POS['D1'])
        return e, last, x

    dec, _ = run(sup, 1.0, 0.6, swapped)
    assert dec.state_remap == {'D1': 'D2', 'D2': 'D1'}
    assert dec.swarm_mode == 'LAND' and not dec.disarm
    assert {'D1', 'D2'} <= set(dec.ctrl_ids)  # flown closed loop with the corrected table
    assert np.allclose(dec.overrides['D1'][0][:2], POS['D1'][:2], atol=0.05)  # lands where body D1 really is
    assert not dec.resume_ok
    assert any(f.kind == 'IDENTITY_SWAP_REMAPPED' for f in sup.faults)


def test_estimate_jumping_onto_another_drone_makes_it_an_identity_suspect():
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def onto(t):
        e, last, x = nominal(t)
        e['D3'] = est((POS['D4'][0] - 0.05, POS['D4'][1], 1.0))  # D3's label now reads D4's body
        return e, last, x

    dec, _ = run(sup, 1.0, 0.6, onto)
    assert dec.authority['D3'] == 'FALLBACK' and 'D3' not in dec.ctrl_ids
    assert any(f.kind in ('IDENTITY_SUSPECT', 'ESTIMATES_COINCIDE') for f in sup.faults)
    assert dec.swarm_mode in ('HOLD', 'LAND') and not dec.disarm


def test_frozen_camera_frame_counts_as_no_detection():
    """Tech report #2: a driver republishing the same frame kept the estimator 'TRACKING' while the drone flew blind."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 0.5, nominal)
    frozen = np.array(POS['D2'])

    def mk(t):
        e, last, x = nominal(t)
        det = {d: (t, np.array(POS[d]) + np.random.default_rng(int(t * 1e3)).normal(0, 0.002, 3)) for d in IDS}
        det['D2'] = (t, frozen.copy())
        return e, last, {'detections': det}

    dec, _ = run(sup, 0.5, 1.6, mk)
    assert any(f.kind == 'CAMERA_FRAME_FROZEN' and f.drone == 'D2' for f in sup.faults)
    assert sup.mode['D2'] == 'LAND' and dec.authority['D2'] == 'FALLBACK'


# ---------------------------------------------------------------------------------------------- RC link
def test_rc_link_loss_makes_an_uncommandable_obstacle_and_neighbours_keep_clear():
    """Audit: link loss was only logged (WARN) while the others flew on through the falling drone's airspace."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)
    near = {**POS, 'D1': (0.6, -1.0, 1.0)}  # D1 hovering 0.4 m beside D2

    def lost(t):
        e = {d: est(near[d]) for d in IDS}
        link = {d: True for d in IDS}
        link['D2'] = False
        return e, {d: t for d in IDS}, {'link_ok': link}

    dec, t = run(sup, 1.0, 0.5, lost)
    assert dec.authority['D2'] == 'NO_LINK' and 'D2' not in dec.ctrl_ids
    assert 'D2' in dec.keepout and dec.swarm_mode == 'HOLD'
    assert 'D2' in dec.fallback_rc  # safe probe packet keeps being sent
    cx, cy, r = dec.keepout['D2']
    hold_xy = dec.overrides['D1'][0][:2]
    assert math.hypot(hold_xy[0] - cx, hold_xy[1] - cy) >= r  # D1's hold point pushed out of D2's column
    dec, t = run(sup, t, 1.0, lost)
    assert sup.mode['D2'] == 'LAND'

    def back(tt):
        e = {d: est(near[d]) for d in IDS}
        return e, {d: tt for d in IDS}, {'link_ok': {d: True for d in IDS}}

    dec, _ = run(sup, t, 0.1, back)
    assert dec.authority['D2'] == 'CLOSED_LOOP' and 'D2' in dec.ctrl_ids
    assert np.allclose(dec.overrides['D2'][0][:2], near['D2'][:2], atol=0.02)  # re-based where it is now


# ---------------------------------------------------------------------------------------------- controller availability
def test_flapping_controller_block_still_escalates():
    """Audit: escalation fired on EXACTLY 25 / 100 consecutive ticks and reset on any good tick."""
    sup = FaultSupervisor(IDS)
    t = 0.0
    for k in range(400):
        t += DT
        dec = step(sup, t, controller_ok=(k % 4 == 3), controller_reason='TEST')
    assert dec.swarm_mode == 'LAND'
    assert any(f.kind == 'CONTROLLER_BLOCKED' for f in sup.faults)


def test_open_loop_time_limit_hands_every_drone_to_supervisor_fallback_and_recovers():
    sup = FaultSupervisor(IDS)
    t = 0.0
    for _ in range(int(1.7 / DT)):
        t += DT
        dec = step(sup, t, controller_ok=False, controller_reason='TEST')
    assert all(dec.authority[d] == 'FALLBACK_CTRL' for d in IDS)
    assert set(dec.fallback_rc) == set(IDS) and set(dec.ctrl_ids) == set(IDS)  # still computed (shadow)
    for _ in range(int(0.5 / DT)):
        t += DT
        dec = step(sup, t, controller_ok=True)
    assert all(dec.authority[d] == 'CLOSED_LOOP' for d in IDS) and not dec.fallback_rc


# ---------------------------------------------------------------------------------------------- separation
def test_separation_is_an_ellipsoid_vertical_overlap_is_a_breach():
    """Downwash: the same column 0.40 m apart vertically is a breach; 0.40 m side by side is not."""
    sup = FaultSupervisor(IDS)
    e = nominal_estimates()
    e['D2'] = est((-1.0, -1.0, 1.40))  # straight above D1
    dec = step(sup, 0.02, e)
    assert any(f.kind == 'SEPARATION_BREACH' for f in sup.faults)
    sup2 = FaultSupervisor(IDS)
    e = nominal_estimates()
    e['D2'] = est((-0.60, -1.0, 1.0))  # 0.40 m beside D1
    dec = step(sup2, 0.02, e)
    assert dec.swarm_mode == 'CONTINUE'


def test_landing_columns_are_spread_horizontally():
    sup = FaultSupervisor(IDS)
    e = nominal_estimates()
    e['D2'] = est((-0.70, -1.0, 1.0))  # 0.30 m from D1 when the swarm lands
    sup.request_land(0.0, e, 'test')
    dec = step(sup, 0.02, e)
    d12 = np.linalg.norm(dec.overrides['D1'][0][:2] - dec.overrides['D2'][0][:2])
    assert d12 >= SupervisorConfig().land_column_min_xy_m - 1e-6
    assert dec.overrides['D2'][1][2] == 0.0  # waits at height until it is over its own column


# ---------------------------------------------------------------------------------------------- battery sag / thrust
def test_rising_vertical_trim_lands_that_drone_before_it_sags():
    """User's battery-sag question: the PID integrator saturates at ~3 % thrust; the supervisor lands the drone."""
    sup = FaultSupervisor(IDS)
    t = 0.0
    cmds = {d: np.zeros(3) for d in IDS}
    for _ in range(int(3.0 / DT)):  # baseline learned during ACQUIRE
        t += DT
        step(sup, t, controller_ok=True, commands=cmds, phase='ACQUIRE')
    for k in range(int(8.0 / DT)):
        t += DT
        c2 = dict(cmds)
        c2['D2'] = np.array([0.0, 0.0, min(0.6, 0.1 * k * DT)])
        dec = step(sup, t, controller_ok=True, commands=c2)
    assert sup.mode['D2'] == 'LAND' and any(f.kind == 'THRUST_MARGIN_LOW' for f in sup.faults)
    assert not dec.disarm


def test_persistent_altitude_deficit_lands_that_drone():
    sup = FaultSupervisor(IDS)
    refs = {d: np.array(POS[d]) for d in IDS}
    e = nominal_estimates()
    e['D4'] = est((1.0, 1.0, 0.80))  # 0.20 m below its reference
    t = 0.0
    for _ in range(int(2.0 / DT)):
        t += DT
        dec = step(sup, t, e, refs=refs, controller_ok=True)
    assert sup.mode['D4'] == 'LAND' and any(f.kind == 'ALTITUDE_DEFICIT' for f in sup.faults)


def _deficit_run(secs, d4_est, cmds=None, t0=0.0, sup=None):
    sup = sup or FaultSupervisor(IDS)
    refs = {d: np.array(POS[d]) for d in IDS}
    t = t0
    for _ in range(int(secs / DT)):
        t += DT
        e = nominal_estimates()
        e['D4'] = d4_est(t)
        step(sup, t, e, refs=refs, controller_ok=cmds is not None,
             commands=None if cmds is None else {**{d: np.zeros(3) for d in IDS}, 'D4': np.array(cmds(t), float)})
    return sup, t


def _deficit_fired(sup):
    return sup.mode['D4'] == 'LAND' or any(f.kind == 'ALTITUDE_DEFICIT' for f in sup.faults)


def test_deficit_not_counted_while_climbing_with_thrust_to_spare():
    """tag altdef (live_20261204_003100): 0.20 m low but climbing at 0.15 m/s with a modest command -> no land."""
    sup, _ = _deficit_run(3.0, lambda t: est((1.0, 1.0, 0.80), vel=(0, 0, 0.15)), cmds=lambda t: (0, 0, 0.2))
    assert not _deficit_fired(sup)


def test_deficit_counts_at_the_command_cap_or_when_not_rising():
    sup, _ = _deficit_run(2.0, lambda t: est((1.0, 1.0, 0.80), vel=(0, 0, 0.15)), cmds=lambda t: (0, 0, 0.95))
    assert _deficit_fired(sup)                                     # climbing, but only at the thrust cap
    sup, _ = _deficit_run(2.0, lambda t: est((1.0, 1.0, 0.80), vel=(0, 0, -0.02)), cmds=lambda t: (0, 0, 0.3))
    assert _deficit_fired(sup)                                     # not rising


def test_deficit_timer_is_fair_and_cleared_near_the_reference():
    # 1.0 s low, 1.0 s at 0.10 m low (between clear 0.08 and 0.15: drains at 1x), 1.0 s low -> 1.0 s total < 1.5 s
    low = lambda t: est((1.0, 1.0, 0.80 if (t % 2.0) < 1.0 else 0.90))
    sup, _ = _deficit_run(3.0, low, cmds=lambda t: (0, 0, 0.9))
    assert not _deficit_fired(sup)
    # old 0.5x drain would have fired: 1.0 -> 0.5 -> 1.5
    sup = FaultSupervisor(IDS)
    _deficit_run(1.0, lambda t: est((1.0, 1.0, 0.80)), cmds=lambda t: (0, 0, 0.9), sup=sup)
    assert sup._deficit_acc['D4'] > 0.9
    _deficit_run(0.1, lambda t: est((1.0, 1.0, 0.95)), cmds=lambda t: (0, 0, 0.9), t0=1.0, sup=sup)
    assert sup._deficit_acc['D4'] == 0.0                           # within 0.08 m: cleared


def test_battery_voltage_and_link_rtt_monitors():
    sup = FaultSupervisor(IDS)
    dec, t = run(sup, 0.0, 3.0, nominal, battery_v={**{d: 3.8 for d in IDS}, 'D1': 3.2})
    assert sup.mode['D1'] == 'LAND' and any(f.kind == 'BATTERY_CRITICAL' for f in sup.faults)
    sup2 = FaultSupervisor(IDS)
    dec, t = run(sup2, 0.0, 1.5, nominal, link_rtt_s={**{d: 0.03 for d in IDS}, 'D3': 0.2})
    assert dec.swarm_mode == 'HOLD' and any(f.kind == 'LINK_LATENCY_HIGH' for f in sup2.faults)


# ---------------------------------------------------------------------------------------------- swarm watchdogs
def test_clock_step_mid_flight_holds():
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 0.5, nominal, clock_offset_s=0.010)
    dec = step(sup, 0.52, clock_offset_s=0.060)
    assert dec.swarm_mode == 'HOLD' and any(f.kind == 'CLOCK_SKEW' for f in sup.faults)


def test_no_progress_watchdog_ends_an_acquire_recovery_livelock():
    """Audit: 120 +/- 40 ms latency looped ACQUIRE / RECOVERY for 150 s with every drone airborne."""
    sup = FaultSupervisor(IDS, SupervisorConfig(acquire_timeout_s=5.0))
    t = 0.0
    for k in range(int(6.0 / DT)):
        t += DT
        dec = step(sup, t, phase='ACQUIRE' if (k // 50) % 2 == 0 else 'RECOVERY')
    assert dec.swarm_mode == 'LAND' and any(f.kind == 'NO_PROGRESS' for f in sup.faults)


def test_camera_moved_holds_then_lands():
    sup = FaultSupervisor(IDS)
    dec = step(sup, 0.02, camera_ref_error_m=0.08)
    assert dec.swarm_mode == 'HOLD'
    dec = step(sup, 0.04, camera_ref_error_m=0.20)
    assert dec.swarm_mode == 'LAND'


# ---------------------------------------------------------------------------------------------- fallback descent
def _fly_fallback(true_hover=1500.0, baro=True, seconds=20.0):
    """1-D vertical plant driven ONLY by the supervisor's fallback throttle for blind drone D1."""
    cfg = SupervisorConfig()
    sup = FaultSupervisor(IDS, cfg)
    z, vz, t = 1.0, 0.0, 0.0
    rng = np.random.default_rng(0)
    for _ in range(int(1.0 / DT)):  # healthy: baro offset learned against the camera height
        t += DT
        step(sup, t, baro={d: (t, POS[d][2] + 0.3) for d in IDS})
    impact, disarmed_at = 0.0, None
    for _ in range(int(seconds / DT)):
        t += DT
        e = nominal_estimates()
        e['D1'] = est((-1.0, -1.0, z), status='LOST', sig=0.5)
        last = {d: t for d in IDS}
        last['D1'] = 1.0
        b = {d: (t, POS[d][2] + 0.3) for d in IDS}
        b['D1'] = (t - 0.1, z + 0.3 + float(rng.normal(0, 0.02)))
        dec = step(sup, t, e, last, baro=b if baro else None)
        if 'D1' in dec.disarm:
            disarmed_at = t
            break
        thr = dec.fallback_rc['D1'][3]
        a = (thr - true_hover) / cfg.rc_per_mps2
        vz += a * DT
        z += vz * DT
        if z <= 0.0:
            impact = max(impact, -vz)
            z, vz = 0.0, max(vz, 0.0)
    return z, impact, disarmed_at


@pytest.mark.parametrize('true_hover', [1470.0, 1500.0, 1535.0])
def test_fallback_descent_on_own_baro_lands_softly_and_disarms_even_with_a_wrong_hover_guess(true_hover):
    z, impact, disarmed_at = _fly_fallback(true_hover=true_hover)
    assert disarmed_at is not None, 'never disarmed (stalled in the air or never detected the ground)'
    assert z < 0.05 and impact < 0.45


def test_fallback_without_any_height_source_is_time_capped():
    z, impact, disarmed_at = _fly_fallback(baro=False, seconds=30.0)
    assert disarmed_at is not None and z < 0.05


def test_no_resume_while_any_drone_is_not_closed_loop():
    sup = FaultSupervisor(IDS)
    sup.request_hold(0.0, nominal_estimates(), 'test')

    def mk(t):
        e, last, x = nominal(t)
        e['D2'] = est(POS['D2'], status='DEGRADED', sig=0.05)
        return e, last, x

    dec, t = run(sup, 0.0, 2.0, mk)
    assert not dec.resume_ok


def test_only_the_label_that_jumped_is_suspected_never_the_drone_it_landed_on():
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def onto(t):
        e, last, x = nominal(t)
        e['D3'] = est((POS['D4'][0] - 0.05, POS['D4'][1], 1.0))
        return e, last, x

    dec, _ = run(sup, 1.0, 0.6, onto)
    assert 'D3' in sup.suspect and 'D4' not in sup.suspect
    assert dec.authority['D4'] == 'CLOSED_LOOP' and 'D4' in dec.ctrl_ids


def test_a_real_swerve_with_tilt_is_a_separation_problem_not_an_identity_problem():
    """combo_wind_and_motor: D4's motor failed and it physically swerved into D1. Treating that as an identity error
    took healthy D1 out of closed-loop control (1.0 m/s landing). Tilt telemetry tells the two apart."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal, attitude={d: (0.0, 0.0) for d in IDS})
    path = {'x': POS['D4'][0]}

    def swerve(t):
        e, last, x = nominal(t)
        path['x'] = max(path['x'] - 0.06, POS['D3'][0] + 0.10)  # 3 m/s towards D3, physically
        e['D4'] = est((path['x'], POS['D4'][1], 1.0), vel=(-3.0, 0.0, 0.0))
        att = {d: (0.0, 0.0) for d in IDS}
        att['D4'] = (math.radians(35), 0.0)  # badly tilted: it is really moving
        return e, last, {'attitude': att}

    dec, _ = run(sup, 1.0, 0.8, swerve)
    assert 'D3' not in sup.suspect and dec.authority['D3'] == 'CLOSED_LOOP'
    assert dec.swarm_mode in ('HOLD', 'LAND') and any(f.kind == 'SEPARATION_BREACH' for f in sup.faults)


def test_short_rc_blip_is_only_logged():
    """link_rc_blackout_short_one: a 0.35 s blackout (link_ok false ~0.2 s) must not HOLD the swarm: MagisV2 replays
    the last sticks for ~0.8 s, and a HOLD costs a full re-plan."""
    sup = FaultSupervisor(IDS)
    run(sup, 0.0, 1.0, nominal)

    def blip(t):
        e, last, x = nominal(t)
        link = {d: True for d in IDS}
        link['D2'] = not (1.0 < t < 1.2)
        return e, last, {'link_ok': link}

    dec, _ = run(sup, 1.0, 1.0, blip)
    assert dec.swarm_mode == 'CONTINUE' and dec.authority['D2'] == 'CLOSED_LOOP'
    assert any(f.kind == 'RC_LINK_GLITCH' for f in sup.faults)


def _land_with_baro(baro_of_t, seconds):
    """D1 lands; its camera estimate sits on the ground; its own baro follows baro_of_t(t) (true height + offset)."""
    sup = FaultSupervisor(IDS, SupervisorConfig(land_style='profile'))   # old profile semantics (tag fwdefault)
    t = 0.0
    for _ in range(int(1.0 / DT)):  # healthy: offset learned at 1.0 m
        t += DT
        step(sup, t, baro={d: (t, POS[d][2] + 0.3) for d in IDS})
    sup.request_land(t, nominal_estimates(), 'test', drones=['D1'])
    t0 = t
    for _ in range(int(seconds / DT)):
        t += DT
        e = nominal_estimates()
        e['D1'] = est((-1.0, -1.0, 0.02))
        b = {d: (t, POS[d][2] + 0.3) for d in IDS}
        b['D1'] = (t, baro_of_t(t - t0) + 0.3)
        dec = step(sup, t, e, baro=b)
        if 'D1' in dec.disarm:
            return t - t0, sup
    return None, sup


def test_touchdown_on_a_mislabelled_estimate_is_vetoed_while_the_own_baro_is_still_high():
    """vision_identity_swap_at_takeoff: 'D1' estimate was body D2 on the ground -> D1 disarmed in the air (2 m/s)."""
    descending = lambda tt: max(0.6 - 0.15 * tt, 0.0)  # body really at 0.6 m, coming down at 0.15 m/s
    t_dis, sup = _land_with_baro(descending, 8.0)
    veto = SupervisorConfig().baro_touchdown_veto_m
    assert t_dis is not None and t_dis >= (0.6 - veto) / 0.15 - 0.1  # not while its own baro is still above the veto
    assert any(f.kind == 'TOUCHDOWN_VETOED_BY_BARO' for f in sup.faults)


def test_baro_stuck_high_after_a_baro_jump_does_not_keep_a_landed_drone_armed():
    t_dis, sup = _land_with_baro(lambda tt: 0.45, 5.0)  # sensor_baro_jump_one: baro +0.45 m, static
    assert t_dis is not None and t_dis < 3.0


def test_safety_qp_avoidance_is_not_mistaken_for_divergence():
    """phase_lag_motor_mild: the QP moved D1 away from failing D3; that must not put D1 into fallback."""
    sup = FaultSupervisor(IDS)
    sup.request_hold(0.0, nominal_estimates(), 'test')
    t, off = 0.0, 0.0
    for k in range(int(3.0 / DT)):
        t += DT
        if t > 1.2:
            off = min(off + 0.006, 0.8)  # D1 pushed steadily away from its hold point
        e = nominal_estimates()
        e['D1'] = est((POS['D1'][0] - off, POS['D1'][1], 1.0))
        dec = step(sup, t, e, controller_ok=True,
                   controller_diag={'emergency': False, 'tier': 1, 'modified_by_safety': True})
    assert dec.authority['D1'] == 'CLOSED_LOOP' and not any(f.kind == 'TRACKING_DIVERGES' for f in sup.faults)


def test_divergence_without_safety_activity_is_caught():
    sup = FaultSupervisor(IDS)
    sup.request_hold(0.0, nominal_estimates(), 'test')
    t, off = 0.0, 0.0
    for k in range(int(3.0 / DT)):
        t += DT
        if t > 1.2:
            off = min(off + 0.006, 0.8)
        e = nominal_estimates()
        e['D1'] = est((POS['D1'][0] - off, POS['D1'][1], 1.0))
        dec = step(sup, t, e, controller_ok=True, controller_diag={'emergency': False, 'tier': 0})
    assert any(f.kind == 'TRACKING_DIVERGES' and f.drone == 'D1' for f in sup.faults)
    assert dec.authority['D1'] == 'FALLBACK'
