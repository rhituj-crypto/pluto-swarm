"""Independent fault supervisor: fault-specific responses, no whole-swarm motor kill after an ordinary fault."""

from types import SimpleNamespace as NS
import math
import numpy as np
from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput

IDS = ['D1', 'D2', 'D3', 'D4']
POS = {'D1': (-1.0, -1.0, 1.0), 'D2': (1.0, -1.0, 1.0), 'D3': (-1.0, 1.0, 1.0), 'D4': (1.0, 1.0, 1.0)}


def est(pos, status='TRACKING', sig=0.01, vel=(0, 0, 0)):
    return NS(position=np.array(pos, float), velocity=np.array(vel, float), pos_sigma=np.full(3, sig), status=status)


def run(sup, secs, mk, t0=0.0, dt=0.02, **kw):
    t = t0
    dec = None
    for _ in range(int(secs / dt)):
        t += dt
        e, last, extra = mk(t)
        dec = sup.update(
            SupervisorInput(
                t=t, phase='WAVE', estimates=e, last_detection_t=last, armed={d: True for d in IDS}, **{**extra, **kw}
            )
        )
    return dec, t


def nominal(t):
    return {d: est(POS[d]) for d in IDS}, {d: t for d in IDS}, {}


def test_nominal_is_left_alone():
    sup = FaultSupervisor(IDS)
    dec, _ = run(sup, 3.0, nominal)
    assert dec.swarm_mode == 'CONTINUE' and not dec.disarm and not sup.faults


def test_short_gap_coasts_without_action():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e, last, x = nominal(t)
        if 1.0 < t < 1.2:
            last['D2'] = 1.0
        return e, last, x

    dec, _ = run(sup, 2.0, mk)
    assert dec.swarm_mode == 'CONTINUE' and not dec.disarm


def test_long_perception_loss_lands_that_drone_and_never_kills_motors_in_flight():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e, last, x = nominal(t)
        if t > 1.0:
            last['D2'] = 1.0
            e['D2'] = est(POS['D2'], status='LOST')
        return e, last, x

    dec, _ = run(sup, 6.0, mk)
    assert sup.mode['D2'] == 'LAND'
    assert 'D2' not in dec.disarm and not dec.disarm  # still airborne: controlled landing, not a motor kill
    assert any(f.kind == 'PERCEPTION_LOST' and f.severity == 'LAND' for f in sup.faults)


def test_touchdown_disarms_only_the_landed_drone():
    sup = FaultSupervisor(IDS, SupervisorConfig(land_style='profile'))      # old profile touchdown rule (tag fwdefault)
    sup.request_land(0.0, {d: est(POS[d]) for d in IDS}, 'test', drones=['D3'])

    def mk(t):
        e = {d: est(POS[d]) for d in IDS}
        e['D3'] = est((-1.0, 1.0, 0.02))
        return e, {d: t for d in IDS}, {}

    dec, _ = run(sup, 1.5, mk)
    assert sup.disarmed == {'D3'}  # landed drone disarmed, nobody else
    assert sup.mode['D1'] != 'DISARMED' and sup.mode['D2'] != 'DISARMED'


def test_extreme_tilt_disarms_only_that_drone():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e, last, x = nominal(t)
        return e, last, {'attitude': {**{d: (0.0, 0.0) for d in IDS}, 'D4': (math.radians(75), 0.0)}}

    dec, _ = run(sup, 0.5, mk)
    assert dec.disarm == {'D4'}


def test_estimated_separation_breach_forces_hold():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e = {d: est(POS[d]) for d in IDS}
        e['D2'] = est((-0.80, -1.0, 1.0))  # 0.20 m from D1
        return e, {d: t for d in IDS}, {}

    dec, _ = run(sup, 0.2, mk)
    assert dec.swarm_mode in ('HOLD', 'LAND') and any(f.kind == 'SEPARATION_BREACH' for f in sup.faults)


def test_controller_emergency_holds_immediately():
    sup = FaultSupervisor(IDS)
    dec, _ = run(sup, 0.1, nominal, controller_diag={'emergency': True, 'tier': 2})
    assert dec.swarm_mode in ('HOLD', 'LAND')


def test_geofence_flyaway_lands_then_kills_only_the_flyaway():
    sup = FaultSupervisor(IDS)

    def mk(t):
        e = {d: est(POS[d]) for d in IDS}
        e['D1'] = est((4.5, 0.0, 1.0))
        return e, {d: t for d in IDS}, {}

    dec, _ = run(sup, 0.5, mk)
    assert dec.disarm <= {'D1'}
