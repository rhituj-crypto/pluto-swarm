"""hardware_mission.launch.py: zero-argument defaults (D455 local, line, 18 s wave), start-up summary and guards."""
import importlib.util
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, '..', '..', 'src', 'swarm_v4'))
LAUNCH = os.path.join(SRC, 'launch', 'hardware_mission.launch.py')
CFG = os.path.join(SRC, 'config')


@pytest.fixture(scope='module')
def mod():
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('hardware_mission_launch_defaults', LAUNCH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def defaults(mod):
    out = {}
    for a in mod.generate_launch_description().entities:
        if hasattr(a, 'default_value') and hasattr(a, 'name'):
            out[a.name] = ''.join(getattr(t, 'text', '') for t in (a.default_value or []))
    return out


def test_zero_argument_defaults(mod):
    d = defaults(mod)
    assert d['vision'] == 'd455' and d['d455_port'] == '0' and d['task'] == 'line'
    assert float(d['wave_seconds']) == 18.0 and d['params_file'] == '' and d['hardware_config'] == ''
    assert d['rviz'] == 'false' and d['link_schedule'] == 'free' and d['estimator'] == 'auto'
    assert d['dry_run'] == 'true'


def test_help_texts_describe_all_three_camera_inputs(mod):
    src = open(LAUNCH, encoding='utf-8').read()
    for s in ('D455 tracker on this machine (default)', 'another host (e.g. Windows) streaming over TCP',
              'any webcam through the browser capture page on port 8080 (RGB)', 'experimental'):
        assert s in src
    assert 'drone_params_hardware' not in src and 'wsl.localhost' not in src and '/home/' not in src


@pytest.mark.parametrize('task,out', [('line', ['line']), ('circle', ['circle']), ('hover', ['hover']),
                                      ('line,circle', ['line', 'circle']), (' Circle , line ', ['circle', 'line'])])
def test_tasks_allowed(mod, task, out):
    assert mod.parse_task(task) == out


@pytest.mark.parametrize('task', ['both', 'wave', '', 'line,line', 'hover,line'])
def test_tasks_refused(mod, task):
    with pytest.raises(ValueError, match='not allowed'):
        mod.parse_task(task)


def test_more_than_four_drones_refused(mod):
    mod.check_hardware_drone_count(4)
    with pytest.raises(ValueError, match=r'hardware supports 1-4 drones.*run_v4_mission.sh -n N for 5-10'):
        mod.check_hardware_drone_count(5)


def test_arena_mismatch_refused(mod):
    from swarm_v4.params import load_params
    p = load_params(os.path.join(CFG, 'mission.yaml'))
    mod.check_arena_match({'arena': {'size_x_m': 3.005, 'size_y_m': 2.995}}, p)       # within 1 cm
    with pytest.raises(ValueError, match='arena mismatch'):
        mod.check_arena_match({'arena': {'size_x_m': 3.2, 'size_y_m': 3.0}, '_path': 'hw.yaml'}, p)


def test_summary_block(mod):
    from swarm_v4.params import load_params
    p = load_params(os.path.join(CFG, 'mission.yaml'))
    cfg = {'drones': {'D1': {'marker_id': 2, 'ip': '10.0.0.5'}, 'D2': {'marker_id': 3, 'ip': None}}}
    s = mod.startup_summary(cfg, p, ['line'], 18.0, 'd455 (local)', 'legacy', False)
    lines = s.splitlines()
    assert len(lines) == 4
    assert lines[0].startswith('mission : mission.yaml  task line  wave 18 s  hover 1.00 m  spacing 0.75 m  circle r 0.85 m')
    assert 'geofence x +-1.50 y +-1.50' in lines[1] and 'start area x -1.50..+1.50 y -1.50..+1.50' in lines[1]   # tag arena3 (was x +-1.20)
    assert lines[2] == 'drones  : D1=marker 2 (10.0.0.5)  D2=marker 3 (no ip)'
    assert lines[3] == 'camera  : d455 (local)   estimator legacy   dry_run false'
