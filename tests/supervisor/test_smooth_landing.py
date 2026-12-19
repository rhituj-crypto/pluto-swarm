"""LAND reference (FaultSupervisor._land_ref): exponential slow-down near the ground, smooth start, bounded lead."""
from types import SimpleNamespace

import numpy as np
import pytest

from swarm_v4.controller.supervisor import FaultSupervisor, SupervisorConfig


def est(z, vz=0.0):
    return SimpleNamespace(position=np.array([0.0, 0.0, z]), velocity=np.array([0.0, 0.0, vz]),
                           pos_sigma=(0.01, 0.01, 0.01), status='TRACKING')


def fly_reference(cfg, z0=0.9, follow=True, dt=0.02, seconds=15.0):
    """Drone that tracks the reference perfectly (follow=True) or hovers in place (follow=False)."""
    sup = FaultSupervisor(['D1'], cfg)
    sup.request_land(0.0, {'D1': est(z0)}, 'test')
    z, out = z0, []
    for k in range(1, int(seconds / dt)):
        zr, vz, az = sup._land_ref(k * dt, 'D1', z)
        out.append((k * dt, zr, vz, az))
        if follow:
            z = zr
    return np.array(out)


def test_descent_is_fast_high_and_slows_to_touchdown_speed():
    c = SupervisorConfig(land_style='profile')
    a = fly_reference(c)
    t, zr, vz = a[:, 0], a[:, 1], a[:, 2]
    assert np.all(np.diff(zr) <= 1e-12)                                     # never climbs
    assert (-vz).max() == pytest.approx(c.land_sink_mps, abs=0.02)             # fast up high
    assert -vz[np.argmax(zr < 0.3)] < 0.2                                      # already slower at 0.3 m
    at_ground = -vz[(zr < 0.002) & (zr > c.land_floor_z_m + 1e-6)]
    assert at_ground.max() <= c.land_touchdown_sink_mps + 0.005             # gentle at contact
    assert zr[-1] == pytest.approx(c.land_floor_z_m, abs=0.002)             # settles just below the ground
    assert t[np.argmax(zr <= 0.0)] < 10.0                                   # from 0.9 m within 10 s


def test_descent_starts_without_a_velocity_step():
    a = fly_reference(SupervisorConfig(land_style='profile'))
    assert abs(a[0, 2]) < 0.01 and np.max(np.abs(np.diff(a[:, 2]))) < 0.02   # fades in, no jump between ticks


def test_reference_never_runs_far_below_a_lagging_drone():
    c = SupervisorConfig(land_style='profile')
    a = fly_reference(c, follow=False)                                      # drone stuck at 0.9 m
    assert a[:, 1].min() >= 0.9 - c.land_max_lead_m - 1e-9
