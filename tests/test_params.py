"""config/mission.yaml + swarm_v4/params.py: the one parameter file for planner, controller and supervisor."""
import math

import numpy as np
import pytest

from swarm_v4 import params as P
from swarm_v4.planner.models import PlannerConfig
from swarm_v4.planner.mission import SwarmPlanner
from swarm_v4.controller.core import Config
from swarm_v4.controller.supervisor import SupervisorConfig


def shipped():
    p = P.load_params()
    assert p.get('_path', '').endswith('mission.yaml')
    return p


# The values the code used before the parameter file existed. The shipped file is meant to be edited, so the mapping is
# checked against this fixed copy rather than against whatever the file currently says.
ORIGINAL = """
flight: {max_speed_mps: 0.55, max_accel_xy_mps2: 0.70, max_accel_z_mps2: 0.55, max_tilt_deg: 12.0, hover_height_m: 0.90}
formation: {spacing_m: 0.68, slot_margin_m: 0.25, acquisition_speed_mps: 0.22, acquisition_accel_mps2: 0.40,
            acquisition_schedule: parallel, safety_early_margin_m: 0.12}
wave: {amplitude_m: 0.12, period_s: 6.0, wavelengths_across_formation: 1, ramp_s: 3.0}
rotation: {period_s: 18.0, angular_velocity_radps: null, ramp_s: 5.0}
takeoff: {climb_speed_mps: 0.30, climb_accel_mps2: 0.40, stagger_s: 0.60}
landing: {sink_mps: 0.25, touchdown_sink_mps: 0.08, slowdown_height_m: 0.25, start_ramp_s: 0.8, max_lead_m: 0.12,
          touchdown_height_m: 0.06, touchdown_speed_mps: 0.05, touchdown_dwell_s: 0.40}
pid: {pos_kp: [2.0, 2.0, 1.1], pos_ki: [0.0, 0.0, 0.0], vel_kp: [1.25, 1.25, 1.9], vel_ki: [0.15, 0.15, 0.45],
      vel_kd: [0.2, 0.2, 0.4], derivative_filter_tau_s: 0.06, outer_hz: 25.0, int_accel_limit_xy: 0.25,
      int_accel_limit_z: 0.30, yaw_kp: 1.7, yaw_rate_max_radps: 0.7}
perception_loss: {coast_s: 0.30, hold_gap_s: 0.70, lost_gap_s: 1.20, hold_timeout_s: 6.0}
"""


def test_shipped_file_loads_and_passes_the_startup_checks():
    p = shipped()
    pc = PlannerConfig(**P.mission_planner_kwargs(p))
    P.check_mission(pc, ['circle', 'line'], p)
    Config(**P.controller_overrides(p))
    SupervisorConfig(**P.supervisor_overrides(p))


def test_original_values_reproduce_previous_effective_configuration():
    import yaml

    p = yaml.safe_load(ORIGINAL)
    P.validate(p)
    # planner: exactly what the executives hard-coded before the YAML existed
    old = PlannerConfig(acquisition_schedule='parallel', nominal_spacing=0.68, safety_early_margin_m=0.12,
                        acquisition_velocity_max=0.22, acquisition_accel_max=0.40, slot_margin_m=0.25)
    new = PlannerConfig(**P.mission_planner_kwargs(p))
    assert new == old
    # controller: the tuned core.Config defaults
    a, b = Config(**P.controller_overrides(p)), Config()
    for k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
        np.testing.assert_allclose(getattr(a, k), getattr(b, k))
    for k in ('outer_hz', 'max_vel', 'max_accel_xy', 'max_accel_z', 'max_tilt_rad', 'derivative_filter_tau_s',
              'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp', 'yaw_rate_max'):
        assert getattr(a, k) == pytest.approx(getattr(b, k)), k
    # supervisor and takeoff: unchanged defaults
    assert SupervisorConfig(**P.supervisor_overrides(p)) == SupervisorConfig()
    assert P.takeoff(p) == (0.30, 0.40, 0.60)


def test_unknown_section_or_key_is_an_error():
    with pytest.raises(ValueError, match='unknown section'):
        P.validate({'waves': {'amplitude_m': 0.1}})
    with pytest.raises(ValueError, match='wave.amplitude'):
        P.validate({'wave': {'amplitude': 0.1}})
    with pytest.raises(ValueError, match='list'):
        P.validate({'pid': {'vel_kp': [1.0, 2.0]}})


def test_shared_speed_limit_feeds_planner_and_controller():
    p = {'flight': {'max_speed_mps': 0.4, 'max_tilt_deg': 10}}
    assert PlannerConfig(**P.planner_overrides(p)).velocity_max == 0.4
    c = Config(**P.controller_overrides(p))
    assert c.max_vel == 0.4 and c.max_tilt_rad == pytest.approx(math.radians(10))


def test_angular_velocity_overrides_rotation_period():
    o = P.planner_overrides({'rotation': {'period_s': 18.0, 'angular_velocity_radps': 0.5}})
    assert o['rotation_period_s'] == pytest.approx(2 * math.pi / 0.5)


def _line_wave_planner(cycles, n):
    """A planner wired just enough to evaluate the closed-form line wave reference."""
    from types import SimpleNamespace

    pl = SwarmPlanner(PlannerConfig(wave_cycles=cycles))
    pl.ids = [f'D{i+1}' for i in range(n)]
    pl.drone_slot = {d: i for i, d in enumerate(pl.ids)}
    pl.task = 'line'
    pl.stop_tau = None
    pl.formation = SimpleNamespace(slots=np.zeros((n, 3)), angle=0.0, radius=1.0, center_xy=np.zeros(2))
    return pl


def test_wavelengths_across_formation_sets_the_per_drone_phase_step():
    n = 6
    for k in (1.0, 2.0):
        pl = _line_wave_planner(k, n)
        z = [pl._wave_reference(d, 10.0, 10.0).position[2] for d in pl.ids]   # base_t past the ramp
        w = 2 * math.pi / pl.cfg.wave_period_s
        expect = [pl.cfg.hover_z + pl.cfg.wave_amplitude * math.sin(w * 10.0 - 2 * math.pi * k * j / n)
                  for j in range(n)]
        np.testing.assert_allclose(z, expect, atol=1e-9)


def test_circle_needs_whole_wavelengths_and_wave_must_respect_speed_limit():
    with pytest.raises(ValueError, match='whole number'):
        P.check_mission(PlannerConfig(wave_cycles=1.5), ['circle'])
    P.check_mission(PlannerConfig(wave_cycles=1.5), ['line'])            # fine for a line
    with pytest.raises(ValueError, match='too fast'):
        P.check_mission(PlannerConfig(wave_amplitude=0.3, wave_period_s=2.0), ['line'])
    with pytest.raises(ValueError, match='too sharp'):   # steady A*w^2 = 0.79 m/s^2 cannot be flown at all
        P.check_mission(PlannerConfig(wave_amplitude=0.32, wave_period_s=4.0), ['line'])


def test_wave_peaks_match_the_reference_the_planner_flies():
    """nominal_wave_peaks must equal the max over the actual _wave_reference samples (line and circle)."""
    from types import SimpleNamespace
    from swarm_v4.planner.mission import nominal_wave_peaks

    n = 4
    for task, radius in (('line', 0.0), ('circle', 0.51)):
        cfg = PlannerConfig(wave_amplitude=0.32)
        pl = _line_wave_planner(1.0, n)
        pl.cfg = cfg
        pl.task = task
        pl.formation = SimpleNamespace(slots=np.zeros((n, 3)), angle=0.0, radius=radius, center_xy=np.zeros(2))
        vmax = amax = 0.0
        for t in np.arange(0.0, 12.0, 0.01):
            for d in pl.ids:
                s = pl._wave_reference(d, t, t)
                vmax, amax = max(vmax, np.linalg.norm(s.velocity)), max(amax, np.linalg.norm(s.acceleration))
        v, a = nominal_wave_peaks(cfg, task, radius)
        assert v == pytest.approx(vmax, rel=0.02) and a == pytest.approx(amax, rel=0.02), (task, v, vmax, a, amax)


def test_large_amplitude_wave_is_made_flyable_by_a_longer_ramp():
    """0.32 m / 6 s used to be refused mid-mission ('Nominal wave exceeds ...'): the old bound summed term maxima."""
    from swarm_v4.planner.mission import nominal_wave_peaks

    pc = PlannerConfig(**P.mission_planner_kwargs({'wave': {'amplitude_m': 0.32}}))
    notes = P.check_mission(pc, ['line'], {})
    assert notes and pc.wave_ramp_s > 3.0
    v, a = nominal_wave_peaks(pc, 'line')
    assert a <= P.WAVE_Z_ACCEL_SHARE * P.DEFAULT_MAX_ACCEL_Z + 1e-9 and v <= pc.velocity_max
    # the original default wave needs no adjustment
    import yaml

    p0 = yaml.safe_load(ORIGINAL)
    pc0 = PlannerConfig(**P.mission_planner_kwargs(p0))
    assert P.check_mission(pc0, ['circle', 'line'], p0) == [] and pc0.wave_ramp_s == 3.0
