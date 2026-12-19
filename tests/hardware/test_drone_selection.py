"""SWARM_HARDWARE_DRONES / drones:= : fly a subset (e.g. ONE drone) of the drones listed in hardware.yaml."""
import os

import pytest
import yaml

from swarm_v4.hardware import preflight
from swarm_v4.hardware.config import (DRONES_ENV, SKIP_CALIBRATION_ENV, HardwareConfigError, build_config,
                                      drone_summary, load_hardware_config, marker_table, selected_drones)
from swarm_v4.hardware.rc_map import map_throttle

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'launch', 'hardware_mission.launch.py'))
COMPOSE = os.path.normpath(os.path.join(HERE, '..', '..', 'docker-compose.yml'))


@pytest.fixture(autouse=True)
def _env(monkeypatch):
    monkeypatch.delenv(DRONES_ENV, raising=False)
    monkeypatch.setenv(SKIP_CALIBRATION_ENV, '1')          # no calibration file in these synthetic configs


def write_cfg(tmp_path, drones=None):
    drones = drones if drones is not None else {f'D{i}': {'ip': f'10.0.0.{i}', 'marker_id': i - 1} for i in range(1, 5)}
    p = tmp_path / 'hw.yaml'
    p.write_text(yaml.safe_dump({'drones': drones}))
    return str(p)


@pytest.mark.parametrize('raw, ids', [('', []), ('D1', ['D1']), ('d1', ['D1']), ('1', ['D1']), (' D1 , D3 ', ['D1', 'D3']),
                                      ('D2,D2', ['D2']), ('D1;D4', ['D1', 'D4']), ('1,2', ['D1', 'D2']),
                                      ('4', ['D1', 'D2', 'D3', 'D4']), ('m2,m3', ['m2', 'm3']), (' M3 , m02 ', ['m3', 'm2'])])
def test_parse_selection(raw, ids):
    assert selected_drones(raw) == ids


def test_no_selection_keeps_every_drone(tmp_path):
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1', 'D2', 'D3', 'D4']
    assert cfg['_drone_selection'] == []


def test_one_drone_selected(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D1')
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1']
    assert marker_table(cfg) == {0: 'D1'}                 # other drones' markers are then ignored as unknown ids
    assert cfg['_drone_selection'] == ['D1']


def test_two_drones_keep_their_settings(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D2,D1')
    cfg = load_hardware_config(write_cfg(tmp_path), require_complete=True)
    assert list(cfg['drones']) == ['D1', 'D2']
    assert cfg['drones']['D2']['ip'] == '10.0.0.2' and cfg['drones']['D2']['marker_id'] == 1


@pytest.mark.parametrize('sel', ['D3', 'D1,D3', 'D2'])
def test_selection_must_start_at_d1_and_stay_consecutive(tmp_path, monkeypatch, sel):
    monkeypatch.setenv(DRONES_ENV, sel)
    with pytest.raises(HardwareConfigError, match='consecutive'):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


def test_unselected_drones_need_no_ip(tmp_path, monkeypatch):
    path = write_cfg(tmp_path, {'D1': {'ip': '10.0.0.1'}, 'D2': {'ip': None}, 'D3': {'ip': None}})
    with pytest.raises(HardwareConfigError, match='ip'):
        load_hardware_config(path, require_complete=True)
    monkeypatch.setenv(DRONES_ENV, 'D1')
    assert list(load_hardware_config(path, require_complete=True)['drones']) == ['D1']


def test_unknown_drone_is_an_error(tmp_path, monkeypatch):
    monkeypatch.setenv(DRONES_ENV, 'D1,D7')
    with pytest.raises(HardwareConfigError, match='D7 not in'):
        load_hardware_config(write_cfg(tmp_path), require_complete=True)


def test_preflight_cli_flag_sets_the_switch(tmp_path, monkeypatch):
    seen = {}
    monkeypatch.setattr(preflight, 'check', lambda cfg, seconds, watch: seen.setdefault('cfg', cfg) is not None)
    assert preflight.main(['--config', write_cfg(tmp_path), '--drones', 'd1']) == 0
    assert list(seen['cfg']['drones']) == ['D1']


# markers in write_cfg: D1..D4 carry 0..3
def load_sel(tmp_path, monkeypatch, sel, drones=None):
    monkeypatch.setenv(DRONES_ENV, sel)
    return load_hardware_config(write_cfg(tmp_path, drones), require_complete=True)


def test_count_form(tmp_path, monkeypatch):
    assert list(load_sel(tmp_path, monkeypatch, '3')['drones']) == ['D1', 'D2', 'D3']
    assert len(load_sel(tmp_path, monkeypatch, '4')['drones']) == 4
    with pytest.raises(HardwareConfigError, match='D5 not in'):
        load_sel(tmp_path, monkeypatch, '5')


@pytest.mark.parametrize('sel', ['0', '11'])
def test_count_out_of_range(sel):
    with pytest.raises(HardwareConfigError, match=r'1\.\.10'):
        selected_drones(sel)


@pytest.mark.parametrize('sel,ips', [('m2,m3', ['10.0.0.3', '10.0.0.4']), ('m3,m2', ['10.0.0.4', '10.0.0.3']),
                                     ('m3', ['10.0.0.4']), ('m2,m3,m0', ['10.0.0.3', '10.0.0.4', '10.0.0.1'])])
def test_marker_form_renumbers_in_the_given_order(tmp_path, monkeypatch, sel, ips):
    cfg = load_sel(tmp_path, monkeypatch, sel)
    assert list(cfg['drones']) == [f'D{i + 1}' for i in range(len(ips))]
    assert [e['ip'] for e in cfg['drones'].values()] == ips
    assert list(marker_table(cfg)) == [int(t[1:]) for t in sel.split(',')]


def test_marker_form_moves_all_settings_and_needs_no_other_ip(tmp_path, monkeypatch):
    drones = {'D1': {'ip': None, 'marker_id': 2}, 'D2': {'ip': None, 'marker_id': 1},
              'D3': {'ip': '10.0.0.7', 'marker_id': 3, 'roll_trim': -10, 'hover_throttle': 1660, 'throttle_max': 1880}}
    e = load_sel(tmp_path, monkeypatch, 'm3', drones)['drones']['D1']
    assert (e['ip'], e['marker_id'], e['roll_trim'], e['hover_throttle'], e['throttle_max']) == ('10.0.0.7', 3, -10, 1660, 1880)


def test_marker_default_is_taken_from_the_listed_id(tmp_path, monkeypatch):
    drones = {'D1': {'ip': '10.0.0.1'}, 'D2': {'ip': '10.0.0.2'}}          # markers 0 and 1 by default
    cfg = load_sel(tmp_path, monkeypatch, 'm1', drones)
    assert cfg['drones']['D1']['ip'] == '10.0.0.2' and cfg['drones']['D1']['marker_id'] == 1


def test_marker_form_errors(tmp_path, monkeypatch):
    with pytest.raises(HardwareConfigError, match=r'no drone with marker 9 .*markers there: 0, 1, 2, 3'):
        load_sel(tmp_path, monkeypatch, 'm2,m9')
    with pytest.raises(HardwareConfigError, match='twice'):
        selected_drones('m2,m2')
    with pytest.raises(HardwareConfigError, match='not both'):
        selected_drones('m2,D1')


def test_summary_line(tmp_path, monkeypatch):
    assert drone_summary(load_sel(tmp_path, monkeypatch, 'm2,m3')) == 'drones: D1=marker 2 (10.0.0.3), D2=marker 3 (10.0.0.4)'


def test_throttle_max_per_drone():
    rc = build_config({'drones': {'D1': {}}})['rc']
    rc['throttle'].update(mode='direct', min=1100, max=1940)
    base = {'hover_throttle': 1900}
    assert map_throttle(1600, rc, base) == 1940                              # default: the global limit
    assert map_throttle(1600, rc, {**base, 'throttle_max': 1880}) == 1880
    with pytest.raises(HardwareConfigError, match='throttle_max'):
        build_config({'drones': {'D1': {'throttle_max': 900}}})


def test_hardware_yaml_sets_no_throttle_max():
    cfg = load_hardware_config(os.path.join(HERE, '..', '..', 'src', 'swarm_v4', 'config', 'hardware.yaml'))
    assert all(e['throttle_max'] is None for e in cfg['drones'].values())


def test_launch_and_compose_declare_the_switch():
    src = open(LAUNCH, encoding='utf-8').read()
    assert "A('drones'" in src and 'SWARM_HARDWARE_DRONES' in src and 'SetEnvironmentVariable(DRONES_ENV' in src
    assert 'SWARM_HARDWARE_DRONES=${HARDWARE_DRONES:-}' in open(COMPOSE, encoding='utf-8').read()
