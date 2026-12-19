"""params `base:` files, the simulation's file choice by drone count, and ground layouts inside the start area."""
import os

import pytest

from swarm_v4 import params as P
from swarm_v4.nodes.v4_common import start_layout

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = os.path.join(ROOT, 'src', 'swarm_v4', 'config')


def write(d, name, text):
    (d / name).write_text(text)
    return str(d / name)


# ------------------------------------------------------------------------------------------------------------ base:
def test_child_wins_and_the_rest_is_inherited(tmp_path):
    write(tmp_path, 'a.yaml', 'flight: {hover_height_m: 0.7, max_tilt_deg: 10}\nwave: {amplitude_m: 0.1}\n'
                              'formation: {line: {axis: y, center_xy: [0, 1]}}\n')
    write(tmp_path, 'b.yaml', 'base: a.yaml\nflight: {hover_height_m: 0.8}\nwave: {period_s: 5}\n')
    c = write(tmp_path, 'c.yaml', 'base: b.yaml\nflight: {hover_height_m: 0.9}\nformation: {line: {axis: x}}\n')
    p = P.load_params(c)
    assert p['flight'] == {'hover_height_m': 0.9, 'max_tilt_deg': 10}
    assert p['wave'] == {'amplitude_m': 0.1, 'period_s': 5}
    assert p['formation'] == {'line': {'axis': 'x', 'center_xy': [0, 1]}}      # sub-sections merge key by key too
    assert p['_path'] == c
    assert p['_base_paths'] == [str(tmp_path / 'b.yaml'), str(tmp_path / 'a.yaml')]
    assert 'base' not in p


def test_base_path_is_relative_to_the_including_file(tmp_path, monkeypatch):
    (tmp_path / 'sub').mkdir()
    write(tmp_path, 'a.yaml', 'wave: {amplitude_m: 0.1}\n')
    c = write(tmp_path / 'sub', 'c.yaml', 'base: ../a.yaml\n')
    monkeypatch.chdir('/')
    assert P.load_params(c)['wave'] == {'amplitude_m': 0.1}


def test_file_without_base_has_no_base_paths():
    assert P.load_params(os.path.join(CFG, 'mission.yaml'))['_base_paths'] == []


def test_cycle_missing_base_and_too_many_levels(tmp_path):
    a = write(tmp_path, 'a.yaml', 'base: b.yaml\n')
    write(tmp_path, 'b.yaml', 'base: a.yaml\n')
    with pytest.raises(ValueError, match='cycle: a.yaml -> b.yaml -> a.yaml'):
        P.load_params(a)
    with pytest.raises(ValueError, match='cycle'):
        P.load_params(write(tmp_path, 'self.yaml', 'base: self.yaml\n'))
    with pytest.raises(FileNotFoundError, match=r'm\.yaml: base file not found: .*nope\.yaml'):
        P.load_params(write(tmp_path, 'm.yaml', 'base: nope.yaml\n'))
    write(tmp_path, 'l1.yaml', 'wave: {amplitude_m: 0.1}\n')
    for i in (2, 3, 4, 5):
        write(tmp_path, f'l{i}.yaml', f'base: l{i - 1}.yaml\n')
    # 4 levels allowed since 2026-12-06 (gzdefault fix: generated gazebo n>4 file -> gazebo -> sim_mission -> mission)
    assert P.load_params(str(tmp_path / 'l4.yaml'))['wave'] == {'amplitude_m': 0.1}
    with pytest.raises(ValueError, match='more than 4 levels'):
        P.load_params(str(tmp_path / 'l5.yaml'))


@pytest.mark.parametrize('value', ['3', '[a.yaml]', "''", 'null'])
def test_base_must_be_a_path(tmp_path, value):
    with pytest.raises(ValueError, match='base must be'):
        P.load_params(write(tmp_path, 'c.yaml', f'base: {value}\n'))


def test_schema_errors_name_the_file_they_are_in(tmp_path):
    write(tmp_path, 'good.yaml', 'wave: {amplitude_m: 0.1}\n')
    write(tmp_path, 'bad.yaml', 'wave: {amplitud_m: 0.1}\n')
    with pytest.raises(ValueError, match=r'child\.yaml: unknown key wave\.foo'):
        P.load_params(write(tmp_path, 'child.yaml', 'base: good.yaml\nwave: {foo: 1}\n'))
    with pytest.raises(ValueError, match=r'bad\.yaml: unknown key wave\.amplitud_m'):
        P.load_params(write(tmp_path, 'child2.yaml', 'base: bad.yaml\n'))


def test_the_merged_result_is_validated(tmp_path):
    write(tmp_path, 'flat.yaml', 'formation: {line_angle_deg: 90}\n')
    with pytest.raises(ValueError, match=r'child\.yaml \(merged over flat\.yaml\).*set the same value'):
        P.load_params(write(tmp_path, 'child.yaml', 'base: flat.yaml\nformation: {line: {axis: x}}\n'))


def test_sim_scaling_only_changes_the_arena_and_the_geofence():
    a, b = (P.load_params(os.path.join(CFG, f)) for f in ('mission.yaml', 'sim_scaling.yaml'))
    diff = {k for k in a if not k.startswith('_') and a[k] != b[k]}
    assert {'arena', 'geofence'} <= diff
    assert P.arena_box(b) == (3.75, 3.75, a['arena']['max_height_m'])     # 9-10 drones: 7.5 x 7.5 m since 2026-12-05 (was 8 x 8)


# ------------------------------------------------------------------------------------------- simulation file choice
@pytest.mark.parametrize('n,name', [(1, 'sim_mission.yaml'), (4, 'sim_mission.yaml'), (5, 'sim_scaling_n6.yaml'), (6, 'sim_scaling_n6.yaml'),
                                    (7, 'sim_scaling_n8.yaml'), (8, 'sim_scaling_n8.yaml'), (9, 'sim_scaling.yaml'), (10, 'sim_scaling.yaml')])
def test_file_by_drone_count(n, name, monkeypatch):
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    assert os.path.basename(P.sim_params_path(n)) == name
    assert P.sim_params_path(n, '/x/my.yaml') == '/x/my.yaml'
    monkeypatch.setenv(P.ENV_VAR, '/env.yaml')
    assert P.sim_params_path(n) == '/env.yaml' and P.sim_params_path(n, '/x/my.yaml') == '/x/my.yaml'


def launch_actions(monkeypatch, **args):
    pytest.importorskip('launch_ros')
    import importlib.util
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    spec = importlib.util.spec_from_file_location('v4_mission_launch', os.path.join(CFG, '..', 'launch', 'v4_mission.launch.py'))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ctx = LaunchContext()
    for a in mod.generate_launch_description().entities:
        if isinstance(a, DeclareLaunchArgument):
            ctx.launch_configurations[a.name] = ''.join(getattr(t, 'text', '') for t in (a.default_value or []))
    ctx.launch_configurations['gui'] = 'false'
    default_drones = ctx.launch_configurations['drones']
    ctx.launch_configurations.update(args)
    from launch.actions import LogInfo
    acts = mod._start(ctx)
    return default_drones, [''.join(t.text for t in a.msg) for a in acts if isinstance(a, LogInfo)]


def test_launch_start_line_and_defaults(monkeypatch, tmp_path):
    default, lines = launch_actions(monkeypatch)
    # physics:=gazebo is the default since 2026-12-06 (tag gzdefault): 1-4 drones then fly sim_mission_gazebo.yaml;
    # without Gazebo Harmonic the launch falls back to the plant and sim_mission.yaml
    try:
        import gz.sim8  # noqa: F401
        want = 'sim_mission_gazebo.yaml'
    except Exception:  # noqa: BLE001
        want = 'sim_mission.yaml'
    assert default == '4' and f'simulation: 4 drones, params {want} (arena 3.0 x 3.0 m)' in lines
    assert ('simulation: 4 drones, params sim_mission.yaml (arena 3.0 x 3.0 m)'
            in launch_actions(monkeypatch, physics='plant')[1])
    with open(os.path.join(ROOT, 'run_v4_mission.sh')) as f:
        assert '\nDRONES=4;' in f.read()                                 # the script's default agrees
    assert ('simulation: 6 drones, params sim_scaling_n6.yaml (arena 4.5 x 4.5 m)'
            in launch_actions(monkeypatch, drones='6', physics='plant')[1])
    if want == 'sim_mission_gazebo.yaml':        # default gazebo, 5-10 drones: generated file on top of the gazebo gains
        assert ('simulation: 6 drones, params sim_params_gazebo_n6.yaml (arena 4.5 x 4.5 m)'
                in launch_actions(monkeypatch, drones='6', log_dir=str(tmp_path / 'run6'))[1])
    own = write(tmp_path, 'own.yaml', 'wave: {amplitude_m: 0.1}\n')               # no arena section: the built-in 6 m arena
    assert ('simulation: 6 drones, params own.yaml (arena 6.0 x 6.0 m)'
            in launch_actions(monkeypatch, drones='6', params_file=own)[1])


@pytest.mark.parametrize('n', ['0', '11'])
def test_launch_rejects_other_counts(monkeypatch, n):
    with pytest.raises(ValueError, match=r'1\.\.10'):
        launch_actions(monkeypatch, drones=n)


# ---------------------------------------------------------------------------------------------------- ground layout
@pytest.mark.parametrize('n,name', [(1, 'mission.yaml'), (4, 'mission.yaml'), (10, 'sim_scaling.yaml')])
def test_random_layouts_lie_inside_the_start_area(n, name):
    p = P.load_params(os.path.join(CFG, name))
    x0, x1, y0, y1 = P.start_area(p)
    ids = [f'D{i + 1}' for i in range(n)]
    for seed in range(40):
        for q in start_layout(ids, seed, bounds=P.spawn_bounds(p)).values():
            assert x0 < q[0] < x1 and y0 < q[1] < y1


def test_layouts_in_the_builtin_arena_are_unchanged():
    assert P.spawn_bounds({}) == (-2.15, 2.15, -2.15, 2.15)


def test_offline_mission_uses_the_same_layout():
    from swarm_v4.mission.executive import Mission, MissionConfig
    f = os.path.join(CFG, 'mission.yaml')
    m = Mission(MissionConfig(n=4, seed=3, params_file=f))
    ref = start_layout(m.ids, 3, bounds=P.spawn_bounds(P.load_params(f)))
    assert all((m.starts[d] == ref[d]).all() for d in m.ids)
