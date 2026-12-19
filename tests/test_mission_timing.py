"""2026-12-04 (tag mvyaml): values moved from code into mission.yaml / hardware.yaml. Defaults must equal the old literals."""
import importlib.machinery
import os

import pytest

from swarm_v4 import params as P
from swarm_v4.hardware.config import HardwareConfigError, build_config, load_hardware_config

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config')
SRC = os.path.join(HERE, '..', 'src', 'swarm_v4')
MISSION = os.path.join(CFG, 'mission.yaml')

OLD_MISSION_TIMING = {
    'takeoff_identity': {'tol_frac': 0.4, 'tol_max_s': 0.80, 'rise_m': 0.15, 'spurious_m': 0.15, 'hold_s': 0.3,
                         'baseline_n': 10, 'no_rise_s': 15.0, 'late_alone_ok': True},
    'takeoff_timeout': {'base_s': 10.0, 'extra_s': 12.0, 'per_drone_s': 6.0},
    'takeoff_altitude_band_m': 0.15,
    'settle': {'speed_m_s': 0.14, 'tol_m': 0.13, 'dwell_s': 0.5},
    'settle_timeout': {'min_since_takeoff_s': 25.0, 'base_s': 15.0, 'per_drone_s': 3.0},
    'transition': {'settle_timeout_s': 8.0, 'dwell_s': 0.3},
    'camera_view_buffer_frac': 0.7,
}
OLD_CONTROLLER_TIMING = {'max_xy_observation_age_s': 2.5, 'max_z_observation_age_s': 2.5, 'max_estimator_age_s': 0.15,
                         'max_reference_age_s': 0.12, 'compute_deadline_s': 0.035, 'require_source_ages': False}
OLD_PREFLIGHT = {'max_sigma_m': 0.06, 'ground_tol_m': 0.15, 'timeout_s': 8.0, 'controller_max_sigma_m': 0.13}


def write(tmp_path, text):
    p = tmp_path / 'p.yaml'
    p.write_text(f'base: {MISSION}\n' + text)
    return str(p)


# ----------------------------------------------------------------------------------------------- defaults = literals
def test_defaults_equal_the_old_literals():
    assert P.mission_timing({}) == OLD_MISSION_TIMING
    assert P.controller_timing({}) == OLD_CONTROLLER_TIMING
    assert P.preflight_values({}) == OLD_PREFLIGHT


def test_mission_yaml_holds_the_old_literals():
    p = P.load_params(MISSION)
    assert P.mission_timing(p) == OLD_MISSION_TIMING
    assert P.controller_timing(p) == OLD_CONTROLLER_TIMING
    assert P.preflight_values(p) == OLD_PREFLIGHT
    for k in ('mission_timing', 'controller_timing'):
        assert k in p                                        # written out in the file, not only defaults


def test_hardware_defaults_equal_the_old_launch_literals():
    for cfg in (build_config({'drones': {'D1': {}}}), load_hardware_config(os.path.join(CFG, 'hardware.yaml'))):
        assert cfg['link']['heading_max_age_s'] == 0.30
        assert cfg['camera']['max_age_s_d455'] == 0.35 and cfg['camera']['max_age_s_browser'] == 0.18
        assert cfg['camera']['ready_max_age_s'] == 0.35
        assert cfg['rc']['per_rad'] == 1000.0 and cfg['rc']['per_mps2_thrust'] == 75.0
        assert cfg['rc']['throttle']['fallback_below_hover_counts'] == 60.0


# ----------------------------------------------------------------------------------------------- validation
@pytest.mark.parametrize('text', [
    'mission_timing:\n  settle:\n    tol_m: 0.9\n',
    'mission_timing:\n  settle:\n    tolerance: 0.1\n',
    'mission_timing:\n  takeoff_identity:\n    baseline_n: 2.5\n',
    'mission_timing:\n  takeoff_identity:\n    late_alone_ok: 1\n',
    'mission_timing:\n  takeoff_altitude_band_m: 0\n',
    'mission_timing:\n  settle: 0.13\n',
    'mission_timing:\n  bogus: 1\n',
    'controller_timing:\n  require_source_ages: no_thanks\n',
    'controller_timing:\n  compute_deadline_s: 1.0\n',
    'preflight:\n  max_sigma_m: 1.0\n',
    'preflight:\n  timeout_s: -1\n',
])
def test_bad_values_are_refused(tmp_path, text):
    with pytest.raises(ValueError):
        P.load_params(write(tmp_path, text))


@pytest.mark.parametrize('key,val', [('link.heading_max_age_s', 5.0), ('rc.per_rad', 10.0), ('rc.per_mps2_thrust', 0),
                                     ('camera.max_age_s_d455', 0.0), ('rc.throttle.fallback_below_hover_counts', -5)])
def test_bad_hardware_values_are_refused(key, val):
    data = {'drones': {'D1': {}}}
    node = data
    parts = key.split('.')
    for k in parts[:-1]:
        node = node.setdefault(k, {})
    node[parts[-1]] = val
    with pytest.raises(HardwareConfigError):
        build_config(data)


# ----------------------------------------------------------------------------------------------- overrides reach the code
def test_settle_override_changes_the_gate_values(tmp_path):
    p = P.load_params(write(tmp_path, 'mission_timing:\n  settle:\n    tol_m: 0.20\n'))
    mt = P.mission_timing(p)
    assert mt['settle'] == {'speed_m_s': 0.14, 'tol_m': 0.20, 'dwell_s': 0.5}     # only that key changed
    assert {k: v for k, v in mt.items() if k != 'settle'} == {k: v for k, v in OLD_MISSION_TIMING.items() if k != 'settle'}


def test_executives_read_the_yaml_not_literals():
    node = open(os.path.join(SRC, 'swarm_v4', 'nodes', 'v4_executive_node.py'), encoding='utf-8').read()
    for s in ("sg['tol_m']", "sg['speed_m_s']", "sg['dwell_s']", "self.mt['takeoff_altitude_band_m']",
              "tt['extra_s']", "st['per_drone_s']", "tr['dwell_s']", "ti['no_rise_s']", "['camera_view_buffer_frac']"):
        assert s in node
    code = '\n'.join(l.split('#')[0] for l in node.splitlines())
    for old in ('< 0.14', '< 0.13', '12 + 6 *', '15 + 3 *', 'no_rise_after_s=15.0', '* .7'):
        assert old not in code
    sim = open(os.path.join(SRC, 'swarm_v4', 'mission', 'executive.py'), encoding='utf-8').read()
    assert "mt['settle']['tol_m']" in sim and "mt['takeoff_timeout']['base_s']" in sim
    assert 'differs from mission_timing.takeoff_altitude_band_m (hardware)' in sim


def _launch_nodes(params_file=None, **extra):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node
    path = os.path.join(SRC, 'launch', 'hardware_mission.launch.py')
    import importlib.util
    loader = importlib.machinery.SourceFileLoader('hw_launch_mvyaml', path)
    mod = importlib.util.module_from_spec(importlib.util.spec_from_loader('hw_launch_mvyaml', loader))
    loader.exec_module(mod)
    ctx = LaunchContext()
    for a in mod.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            ctx.launch_configurations[a.name] = ''.join(getattr(t, 'text', '') for t in (a.default_value or []))
    ctx.launch_configurations.update({'skip_calibration': 'false', 'drones': '', 'dry_run': 'true',
                                      'params_file': params_file or ''})
    ctx.launch_configurations.update(extra)
    out = {}
    for n in mod._start(ctx):
        if isinstance(n, Node):
            ps = {}
            for p in n._Node__parameters:
                if isinstance(p, dict):
                    for k, v in p.items():
                        ps[''.join(getattr(t, 'text', str(t)) for t in k) if isinstance(k, (list, tuple)) else k] = v
            out[n._Node__node_executable] = ps
    return out


def test_launch_hands_the_yaml_values_to_the_nodes(tmp_path, monkeypatch):
    monkeypatch.delenv('SWARM_HARDWARE_DRONES', raising=False)
    nodes = _launch_nodes()
    ctl, ex, est, sup = (nodes[k] for k in ('controller_node', 'v4_executive_node', 'estimator_node',
                                             'v4_supervisor_node'))
    assert ctl['compute_deadline_s'] == 0.035 and ctl['max_estimator_age_s'] == 0.15 and ctl['max_heading_age_s'] == 0.30
    assert ctl['rc_per_rad'] == 1000.0 and ctl['rc_per_mps2_thrust'] == 75.0 and ctl['max_sigma_m'] == 0.13
    assert ex['preflight_max_sigma_m'] == 0.06 and ex['preflight_timeout_s'] == 8.0
    assert est['camera_max_age_s'] == 0.35 and est['ready_max_xy_age_s'] == 0.35
    assert sup['rc_per_mps2'] == 75.0
    # a YAML change reaches the nodes
    f = write(tmp_path, 'controller_timing:\n  compute_deadline_s: 0.05\npreflight:\n  max_sigma_m: 0.08\n')
    nodes = _launch_nodes(f)
    assert nodes['controller_node']['compute_deadline_s'] == 0.05
    assert nodes['v4_executive_node']['preflight_max_sigma_m'] == 0.08
    # an explicit launch argument still overrides the YAML
    nodes = _launch_nodes(None, rc_per_rad='1200')
    assert nodes['controller_node']['rc_per_rad'] == 1200.0 and nodes['v4_supervisor_node']['rc_per_rad'] == 1200.0


# ----------------------------------------------------------------------------------------------- 2026-12-04 tag cleanup34
def test_link_delay_and_round_trip_from_hardware_yaml(monkeypatch):
    for cfg in (build_config({'drones': {'D1': {}}}), load_hardware_config(os.path.join(CFG, 'hardware.yaml'))):
        assert cfg['link']['command_delay_s'] == 0.06 and cfg['link']['max_round_trip_s'] == 0.15
    monkeypatch.delenv('SWARM_HARDWARE_DRONES', raising=False)
    nodes = _launch_nodes()
    assert nodes['clock_sync_node']['max_round_trip_s'] == 0.15 and nodes['clock_sync_node']['max_uncertainty_s'] == 0.075
    for k in ('controller_node', 'v4_executive_node', 'v4_supervisor_node', 'estimator_node'):
        assert nodes[k]['command_delay_s'] == 0.06
    nodes = _launch_nodes(None, command_delay_s='0.08', max_link_round_trip_s='0.2')       # overrides still work
    assert nodes['controller_node']['command_delay_s'] == 0.08 and nodes['clock_sync_node']['max_round_trip_s'] == 0.2


def _launch_defaults(name):
    pytest.importorskip('launch_ros')
    import importlib.util
    from launch.actions import DeclareLaunchArgument
    path = os.path.join(SRC, 'launch', name)
    loader = importlib.machinery.SourceFileLoader('defaults_' + name.replace('.', '_'), path)
    mod = importlib.util.module_from_spec(importlib.util.spec_from_loader(loader.name, loader))
    loader.exec_module(mod)
    return mod, {a.name: ''.join(getattr(t, 'text', '') for t in (a.default_value or []))
                 for a in mod.generate_launch_description().entities if isinstance(a, DeclareLaunchArgument)}


def test_simulation_defaults_match_hardware():
    _, d = _launch_defaults('v4_mission.launch.py')
    assert d['task'] == 'line' and float(d['wave_seconds']) == 18.0
    sh = open(os.path.join(HERE, '..', 'run_v4_mission.sh'), encoding='utf-8').read()
    assert 'TASK=line; WAVE=18.0' in sh


def test_controller_launch_builds_drone_list_and_params_file():
    from launch import LaunchContext
    mod, d = _launch_defaults('controller.launch.py')
    assert d == {'drones': '4', 'params_file': ''}
    ctx = LaunchContext()
    ctx.launch_configurations.update({'drones': '2', 'params_file': ''})
    mod.get_package_share_directory = lambda name: SRC          # source tree instead of the install
    (node,) = mod._start(ctx)
    assert any(type(p).__name__ == 'ParameterFile' for p in node._Node__parameters)     # controller.yaml
    extra = [p for p in node._Node__parameters if isinstance(p, dict)][0]
    keys = {(''.join(getattr(t, 'text', str(t)) for t in k) if isinstance(k, (list, tuple)) else k): v
            for k, v in extra.items()}
    ids = keys['drone_ids']
    flat = [''.join(getattr(t, 'text', '') for t in x) if isinstance(x, (list, tuple)) else getattr(x, 'text', x)
            for x in ids]
    assert [str(x).split('\n')[0] for x in flat] == ['D1', 'D2']      # launch YAML-encodes list items
