"""2026-12-04 (tag fwland): landing = the Pluto firmware's LAND logic (Magis command.cpp / altitudehold.cpp) on the camera.

constant descent speed (0.50 m/s here, firmware 0.75) ramped in at 1.5 m/s^2; from 2 s into LAND the drone is disarmed as
soon as the camera vertical speed is above -0.08 m/s (and, unlike the firmware, only below 0.15 m); 30 s in LAND -> disarm.
"""
import os
from types import SimpleNamespace as NS

import numpy as np
import pytest

from swarm_v4 import params as P
from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig, SupervisorInput

IDS = ['D1', 'D2', 'D3', 'D4']
POS = {'D1': (-1.0, -1.0, 1.0), 'D2': (1.0, -1.0, 1.0), 'D3': (-1.0, 1.0, 1.0), 'D4': (1.0, 1.0, 1.0)}
DT = 0.02
MISSION = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'swarm_v4', 'config', 'mission.yaml')


def est(pos, vel=(0, 0, 0)):
    return NS(position=np.array(pos, float), velocity=np.array(vel, float), pos_sigma=np.full(3, 0.01), status='TRACKING')


def step(sup, t, e):
    return sup.update(SupervisorInput(t=t, phase='WAVE', estimates=e, last_detection_t={d: t for d in IDS},
                                      armed={d: True for d in IDS}))


def landing(d1_est, secs, cfg=None, t0=0.0):
    """D1 lands; d1_est(t, last_ref) gives its estimate. Returns (sup, [(t, decision)])."""
    sup = FaultSupervisor(IDS, cfg or SupervisorConfig(land_style='firmware'))
    e = {d: est(POS[d]) for d in IDS}
    sup.request_land(t0, e, 'test', drones=['D1'])
    out, ref, t = [], None, t0
    for _ in range(int(round(secs / DT))):
        t += DT
        e['D1'] = d1_est(t - t0, ref)
        dec = step(sup, t, e)
        if 'D1' in dec.overrides:
            ref = dec.overrides['D1']
        out.append((t - t0, dec))
        if sup.mode['D1'] == 'DISARMED':
            break
    return sup, out


def follow(t, ref):
    """A drone that tracks its reference perfectly."""
    if ref is None:
        return est(POS['D1'])
    p, v, _ = ref
    return est(p, v)


def test_descent_speed_ramps_in_at_1_5_then_holds_0_50():
    sup, out = landing(follow, 1.2)
    vz = {round(t, 2): float(dec.overrides['D1'][1][2]) for t, dec in out if 'D1' in dec.overrides}
    assert vz[0.1] == pytest.approx(-0.15, abs=0.04)            # 1.5 m/s^2 x 0.1 s
    assert vz[0.2] == pytest.approx(-0.30, abs=0.04)
    assert vz[0.6] == pytest.approx(-0.50, abs=1e-6) and vz[1.2] == pytest.approx(-0.50, abs=1e-6)   # capped, no slow-down
    z = [float(dec.overrides['D1'][0][2]) for t, dec in out if 'D1' in dec.overrides]
    assert all(b <= a + 1e-9 for a, b in zip(z, z[1:]))         # monotonic descent


def test_reference_reaches_the_floor_at_0_50_and_stops_there():
    sup, out = landing(follow, 3.5)
    refs = [dec.overrides['D1'] for t, dec in out if 'D1' in dec.overrides]
    v_near_floor = [float(v[2]) for p, v, _ in refs if 0.05 < p[2] < 0.3]
    assert v_near_floor and max(v_near_floor) == pytest.approx(-0.50, abs=1e-6)   # firmware: no slow-down phase
    assert min(float(p[2]) for p, _, _ in refs) >= SupervisorConfig().land_floor_z_m - 1e-9


def test_disarms_at_once_when_it_stops_descending_low_after_2_s():
    sup, out = landing(lambda t, ref: est((-1.0, -1.0, 0.03)), 3.0)         # sitting on the floor from the start
    t_dis = out[-1][0]
    assert sup.mode['D1'] == 'DISARMED' and 2.0 <= t_dis < 2.0 + 2 * DT  # not before 2 s, then at once
    assert any(f.kind == 'TOUCHDOWN_DISARM' and 'firmware' in f.detail for f in sup.faults)


def test_no_disarm_in_mid_air_or_while_still_descending():
    sup, _ = landing(lambda t, ref: est((-1.0, -1.0, 0.50)), 6.0)          # stalled at 0.5 m
    assert sup.mode['D1'] == 'LAND'
    sup, _ = landing(lambda t, ref: est((-1.0, -1.0, 0.10), (0, 0, -0.30)), 6.0)   # low but still coming down
    assert sup.mode['D1'] == 'LAND'


def test_30_s_in_land_disarms():
    sup, out = landing(lambda t, ref: est((-1.0, -1.0, 0.50)), 31.0)
    assert sup.mode['D1'] == 'DISARMED' and out[-1][0] == pytest.approx(30.0, abs=2 * DT)
    assert any('LAND timeout' in f.detail for f in sup.faults if f.kind == 'TOUCHDOWN_DISARM')


def test_firmware_is_the_default_and_profile_still_works():
    assert SupervisorConfig().land_style == 'firmware'                  # tag fwdefault
    sup, out = landing(follow, 1.2, cfg=SupervisorConfig(land_style='profile'))
    vz = [float(dec.overrides['D1'][1][2]) for t, dec in out if 'D1' in dec.overrides]
    assert min(vz) > -0.26                                        # old profile: 0.25 m/s at most


def test_mission_yaml_selects_firmware_landing_at_0_50():
    c = SupervisorConfig(**P.supervisor_overrides(P.load_params(MISSION)))
    assert (c.land_style, c.land_fw_descent_mps, c.land_fw_accel_mps2, c.land_fw_touchdown_after_s,
            c.land_fw_touchdown_vz_mps, c.land_fw_touchdown_max_z_m, c.land_fw_timeout_s) == \
        ('firmware', 0.50, 1.5, 2.0, -0.08, 0.15, 30.0)


@pytest.mark.parametrize('text', ['style: fast', 'descent_mps: 2.0', 'descent_accel_mps2: 0', 'timeout_s: 1',
                                  'touchdown_max_height_m: 2'])
def test_bad_landing_values_refused(tmp_path, text):
    f = tmp_path / 'p.yaml'
    f.write_text(f'base: {MISSION}\nlanding:\n  {text}\n')
    with pytest.raises(ValueError):
        P.load_params(str(f))
