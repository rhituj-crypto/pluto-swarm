"""2026-12-01 (on request): lower bound for the auto circle radius (formation.min_circle_radius_m); 0.55 -> 0.75 m at 19:2x."""
import os

import numpy as np
import pytest

from swarm_v4 import params as P
from swarm_v4.planner.geometry import choose_formation
from swarm_v4.planner.models import PlannerConfig

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config')
HOMES = {2: [(0.59, -0.31, 0.7), (-0.61, 0.04, 0.7)],
         3: [(0.8, 0.53, 0.7), (0.48, -0.72, 0.7), (-0.65, 0.08, 0.7)],
         4: [(0.6, 0.5, 0.7), (0.6, -0.6, 0.7), (-0.6, 0.5, 0.7), (-0.6, -0.6, 0.7)]}


def flight_cfg(**kw):
    p = P.load_params(os.path.join(CFG, 'mission.yaml'))
    pc = PlannerConfig(**P.mission_planner_kwargs(p, control_lead_s=0.06))
    for k, v in kw.items():
        setattr(pc, k, v)
    return pc


def test_default_is_off():
    assert PlannerConfig().min_circle_radius_m == 0.0


def test_flight_file_sets_085():
    assert flight_cfg().min_circle_radius_m == 0.85


@pytest.mark.parametrize('n,expected', [(2, 0.85), (3, 0.85), (4, 0.85)])
def test_auto_radius_is_at_least_the_minimum(n, expected):
    f, _ = choose_formation(np.array(HOMES[n], float), 'circle', flight_cfg())
    assert f.radius == pytest.approx(expected, abs=1e-3)


def test_without_minimum_two_drones_get_the_old_0405():
    f, _ = choose_formation(np.array(HOMES[2], float), 'circle', flight_cfg(min_circle_radius_m=0.0))
    assert f.radius == pytest.approx(0.405, abs=1e-3)


def test_explicit_radius_request_is_not_overridden():
    f, _ = choose_formation(np.array(HOMES[2], float), 'circle', flight_cfg(), radius=0.45)
    assert f.radius == pytest.approx(0.45)


def test_lines_unchanged():
    a, _ = choose_formation(np.array(HOMES[3], float), 'line', flight_cfg())
    b, _ = choose_formation(np.array(HOMES[3], float), 'line', flight_cfg(min_circle_radius_m=0.0))
    assert np.allclose(a.slots, b.slots)


def test_bad_value_rejected(tmp_path):
    f = tmp_path / 'p.yaml'
    f.write_text('formation:\n  min_circle_radius_m: 3.0\n')
    with pytest.raises(ValueError):
        P.load_params(str(f))
