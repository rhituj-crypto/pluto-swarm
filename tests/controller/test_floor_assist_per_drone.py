"""2026-12-05 (tag d3assist, on request): per-drone floor assist (hardware.yaml drones.Dn.floor_assist_rc / _until_m).

D3 (marker 3) hopped to 0.21 m, lost the +20 at 0.20 m and fell back to 0.10-0.17 m (020200, 021056): it now gets +40 until
0.40 m; every other drone keeps the global +20 until 0.20 m.
"""
import importlib.util
import os

import pytest

from swarm_v4.controller.core import Config, SwarmController
from swarm_v4.hardware import config as HC

HERE = os.path.dirname(os.path.abspath(__file__))
HW = os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')


def ctl(**kw):
    return SwarmController(Config(floor_assist_rc=20.0, **kw))


def test_global_value_when_no_override():
    k = ctl()
    assert k.floor_assist_rc('D1', 0.05, 'TAKEOFF', 0.0) == 20.0
    assert k.floor_assist_rc('D1', 0.25, 'TAKEOFF', 0.1) == pytest.approx(20.0)    # passed 0.20 -> fade starts
    assert k.floor_assist_rc('D1', 0.25, 'TAKEOFF', 0.7) == 0.0                    # faded after 0.5 s


def test_override_only_for_that_drone():
    k = ctl(floor_assist_rc_overrides={'D2': 40.0}, floor_assist_until_overrides={'D2': 0.40})
    assert k.floor_assist_rc('D2', 0.05, 'TAKEOFF', 0.0) == 40.0
    assert k.floor_assist_rc('D2', 0.35, 'TAKEOFF', 1.0) == 40.0                   # still on at 0.35 m
    assert k.floor_assist_rc('D2', 0.45, 'TAKEOFF', 2.0) == pytest.approx(40.0)    # passes 0.40 -> fade starts
    assert k.floor_assist_rc('D2', 0.45, 'TAKEOFF', 2.6) == 0.0
    assert k.floor_assist_rc('D1', 0.05, 'TAKEOFF', 0.0) == 20.0                   # the other drone unchanged
    assert k.floor_assist_rc('D1', 0.25, 'TAKEOFF', 1.0) == pytest.approx(20.0)    # D1 passes 0.20 -> fade
    assert k.floor_assist_rc('D1', 0.25, 'TAKEOFF', 1.5) == 0.0


def test_override_can_turn_on_assist_when_global_is_off():
    k = SwarmController(Config(floor_assist_rc=0.0, floor_assist_rc_overrides={'D1': 30.0}))
    assert k.floor_assist_rc('D1', 0.05, 'TAKEOFF', 0.0) == 30.0
    assert k.floor_assist_rc('D1', 0.05, 'WAVE', 0.0) == 0.0                       # only TAKEOFF / SETTLE / HOLD


def _launch():
    pytest.importorskip('launch')
    spec = importlib.util.spec_from_file_location('hwlaunch', os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'launch',
                                                                           'hardware_mission.launch.py'))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.mark.parametrize('sel, want', [('', {'D3'}), ('m3', {'D1'}), ('m2,m3', {'D2'}), ('D1,D2', set())])
def test_hardware_yaml_d3_follows_marker_3(monkeypatch, sel, want):
    m = _launch()
    monkeypatch.setenv(HC.DRONES_ENV, sel)
    cfg = HC.load_hardware_config(HW)
    js = m.floor_assist_json(cfg)
    import json
    got = json.loads(js) if js else {}
    assert set(got) == want
    for d in got:
        assert cfg['drones'][d]['marker_id'] == 3 and got[d] == {'rc': 40.0, 'until_m': 0.4}


@pytest.mark.parametrize('key, bad', [('floor_assist_rc', 120), ('floor_assist_until_m', 0.05), ('floor_assist_until_m', 1.0)])
def test_out_of_range_refused(tmp_path, monkeypatch, key, bad):
    monkeypatch.setenv(HC.DRONES_ENV, '')          # all drones (another test may leave a selection without D3)
    text = open(HW).read().replace('floor_assist_rc: 40, floor_assist_until_m: 0.40',
                                   'floor_assist_rc: 40, floor_assist_until_m: 0.40'.replace(
                                       f'{key}: {"40" if key == "floor_assist_rc" else "0.40"}', f'{key}: {bad}'))
    f = tmp_path / 'hardware.yaml'
    f.write_text(text)
    cal = os.path.join(os.path.dirname(HW), 'd455_rgb_1280x720.yaml')
    (tmp_path / 'd455_rgb_1280x720.yaml').write_text(open(cal).read())
    with pytest.raises(Exception):
        HC.load_hardware_config(str(f))
