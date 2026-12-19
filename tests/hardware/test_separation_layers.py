"""Per-layer separation overrides: closer in-flight limits must never shrink the planner's formation."""
import math
from pathlib import Path

import pytest

from swarm_v4 import params as P

CFG = Path(__file__).resolve().parents[2] / 'src' / 'swarm_v4' / 'config' / 'mission.yaml'


def test_site_file_lowers_flight_limits_but_not_the_planner():
    p = P.load_params(CFG)
    c, s, pl = P.controller_overrides(p), P.supervisor_overrides(p), P.planner_overrides(p)
    assert (c['nominal_sep'], c['hard_sep']) == (0.36, 0.36)
    assert s['hard_sep_m'] == 0.35 and s['sep_r_z_m'] == 0.50          # vertical (downwash) radius unchanged
    assert pl['physical_sep_m'] == 0.40 and pl['planning_clearance_m'] == pytest.approx(0.52)   # 2026-12-02 min_separation 0.50 -> 0.40
    assert pl['nominal_spacing'] == 0.75
    sig = math.hypot(0.02, 0.02)                                         # typical hover sigma 2 cm per drone
    assert 0.44 <= c['nominal_sep'] + 0.004 + 3 * sig <= 0.46            # repulsion starts ~0.45 m
    assert 0.38 <= c['hard_sep'] + 0.004 + 1 * sig <= 0.41               # stronger repulsion ~0.40 m


def test_without_layer_keys_everything_follows_min_separation():
    p = {'separation': {'min_separation_m': 0.50}}
    assert P.controller_overrides(p)['hard_sep'] == 0.50
    assert P.controller_overrides(p)['nominal_sep'] == 0.50
    assert P.supervisor_overrides(p)['hard_sep_m'] == 0.50
    assert P.planner_overrides(p)['physical_sep_m'] == 0.50


@pytest.mark.parametrize('sep', [
    {'min_separation_m': 0.5, 'controller_comfort_base_m': 0.36, 'controller_hard_base_m': 0.40},
    {'min_separation_m': 0.5, 'controller_hard_base_m': 0.36, 'supervisor_hold_xy_m': 0.38},
    {'min_separation_m': 0.5, 'supervisor_hold_xy_m': 0.60},
    {'min_separation_m': 0.5, 'controller_comfort_base_m': 0.20},
])
def test_misordered_or_out_of_range_layers_are_refused(sep):
    with pytest.raises(ValueError):
        P.controller_overrides({'separation': sep})
        P.supervisor_overrides({'separation': sep})


def test_unknown_separation_key_still_rejected(tmp_path):
    f = tmp_path / 'x.yaml'
    f.write_text('separation:\n  min_separation_m: 0.5\n  repulsion_m: 0.45\n')
    with pytest.raises(ValueError):
        P.load_params(f)
