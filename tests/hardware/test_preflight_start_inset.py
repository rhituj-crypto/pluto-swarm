"""preflight.start_inset_x_m / start_inset_y_m: the configurable preflight start area (default 0.30 m inside the arena)."""
import os

import pytest

from swarm_v4 import params as P

CFG = os.path.join(os.path.dirname(__file__), '..', '..', 'src', 'swarm_v4', 'config')


def test_defaults_when_absent():
    assert P.preflight_start_insets({}) == (0.30, 0.30)
    assert P.preflight_start_insets({'preflight': None}) == (0.30, 0.30)
    assert P.preflight_start_insets({'preflight': {'start_inset_x_m': 0.1}}) == (0.1, 0.30)


@pytest.mark.parametrize('name', ['mission.yaml'])
def test_bench_files(name):
    assert P.preflight_start_insets(P.load_params(os.path.join(CFG, name))) == (0.0, 0.0)    # tag arena3 (was 0.30, 0.0 axisturn; 0.0, 0.30 before)


@pytest.mark.parametrize('key', ['start_inset_x_m', 'start_inset_y_m'])
@pytest.mark.parametrize('value', [0.0, 0.60])
def test_range_ends_accepted(key, value):
    data = {'preflight': {key: value}}
    P.validate(data)
    assert value in P.preflight_start_insets(data)


@pytest.mark.parametrize('key', ['start_inset_x_m', 'start_inset_y_m'])
@pytest.mark.parametrize('value', [-0.01, 0.61, float('nan'), '0.3', True, None])
def test_bad_values_rejected(key, value):
    data = {'preflight': {key: value}}
    with pytest.raises(ValueError, match=key):
        P.validate(data)
    with pytest.raises(ValueError, match=key):
        P.preflight_start_insets(data)


def test_unknown_key_rejected():
    with pytest.raises(ValueError, match='start_inset_z_m'):
        P.validate({'preflight': {'start_inset_z_m': 0.1}})


# ------------------------------------------------------------------- geofence (flight limits) vs arena (taped floor)
ARENA = {'size_x_m': 3.0, 'size_y_m': 3.0, 'max_height_m': 2.22}


def limits(p):
    """x/y/z limits as the planner, the controller and the supervisor get them."""
    pl, c, s = P.planner_overrides(p), P.controller_overrides(p), P.supervisor_overrides(p)
    return ((pl['x_min'], pl['x_max'], pl['y_min'], pl['y_max'], pl['z_max'], pl['boundary_margin_xy']),
            c['min_xyz'], c['max_xyz'], s['area'], s['z_range'])


def test_geofence_absent_keeps_the_arena_edge():
    for p in ({'arena': ARENA}, {'arena': ARENA, 'geofence': None}):
        pl, lo, hi, area, z = limits(p)
        assert pl == (-1.5, 1.5, -1.5, 1.5, 2.22, 0.0)
        assert lo == pytest.approx((-1.5, -1.5, 0.42)) and hi == pytest.approx((1.5, 1.5, 2.00))
        assert area == (-1.5, 1.5, -1.5, 1.5) and z == pytest.approx((-0.10, 2.02))
    # no arena section either (simulator): no limits are overridden
    assert P.planner_overrides({}) == {} and P.controller_overrides({}) == {} and P.supervisor_overrides({}) == {}


def test_geofence_present_sets_xy_everywhere_and_leaves_z():
    p = {'arena': ARENA, 'geofence': {'half_x_m': 2.0, 'half_y_m': 1.4}}
    pl, lo, hi, area, z = limits(p)
    assert pl == (-2.0, 2.0, -1.4, 1.4, 2.22, 0.0)
    assert lo == pytest.approx((-2.0, -1.4, 0.42)) and hi == pytest.approx((2.0, 1.4, 2.00))
    assert area == (-2.0, 2.0, -1.4, 1.4) and z == pytest.approx((-0.10, 2.02))
    # identical to the old workaround: a wider arena without a geofence section
    assert limits(p) == limits({'arena': {**ARENA, 'size_x_m': 4.0, 'size_y_m': 2.8}})


def test_start_area_uses_the_arena_not_the_geofence():
    assert P.start_area({}) == pytest.approx((-2.7, 2.7, -2.7, 2.7))                        # built-in 6 m arena - 0.30
    assert P.start_area({'arena': ARENA}) == pytest.approx((-1.2, 1.2, -1.2, 1.2))
    p = {'arena': ARENA, 'geofence': {'half_x_m': 2.0, 'half_y_m': 1.5}}
    assert P.start_area(p) == pytest.approx((-1.2, 1.2, -1.2, 1.2))
    p['preflight'] = {'start_inset_x_m': 0.0, 'start_inset_y_m': 0.5}
    assert P.start_area(p) == pytest.approx((-1.5, 1.5, -1.0, 1.0))


@pytest.mark.parametrize('name', ['mission.yaml'])
def test_bench_files_fence_and_start_area(name):
    p = P.load_params(os.path.join(CFG, name))
    assert P.start_area(p) == pytest.approx((-1.5, 1.5, -1.5, 1.5))           # tag arena3: insets 0 (was x +-1.2, axisturn)
    assert P.supervisor_overrides(p)['area'] == (-1.5, 1.5, -1.5, 1.5)          # tag fence15


@pytest.mark.parametrize('key', ['half_x_m', 'half_y_m'])
@pytest.mark.parametrize('value', [0.49, 5.01, float('nan'), '2', True, None])
def test_bad_geofence_values_rejected(key, value):
    g = {'half_x_m': 2.0, 'half_y_m': 1.5, key: value}
    with pytest.raises(ValueError, match=key):
        P.validate({'geofence': g})
    with pytest.raises(ValueError, match=key):
        P.planner_overrides({'arena': ARENA, 'geofence': g})


def test_geofence_range_ends_accepted():
    P.validate({'geofence': {'half_x_m': 0.5, 'half_y_m': 5.0}})


def test_incomplete_geofence_rejected():
    with pytest.raises(ValueError, match='half_y_m'):
        P.planner_overrides({'arena': ARENA, 'geofence': {'half_x_m': 2.0}})
    with pytest.raises(ValueError, match='arena'):
        P.planner_overrides({'geofence': {'half_x_m': 2.0, 'half_y_m': 1.5}})
