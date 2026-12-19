"""Mission Setup reader (Step 3): repo loaders, launch defaults, and the three drone identities kept apart."""
import os
import re

from pluto_dashboard_adapter import hw_setup


def test_launch_defaults_match_the_launch_file():
    src = open(hw_setup.LAUNCH_FILE, encoding='utf-8').read()
    for k, v in hw_setup.LAUNCH_DEFAULTS.items():
        m = re.search(r"A\('" + k + r"',\s*default_value=('([^']*)'|EnvironmentVariable)", src)
        assert m, f'{k} not declared in hardware_mission.launch.py'
        if m.group(2) is not None:
            assert m.group(2) == v, f'{k}: launch default {m.group(2)!r}, dashboard shows {v!r}'


def test_effective_values_from_the_files():
    s = hw_setup.mission_setup('')
    e = s['effective']
    assert e['task'] == 'line' and e['waveSeconds'] == 18.0 and e['dryRun'] is True
    assert e['wavePeriodS'] > 0 and e['hoverHeightM'] > 0 and e['staggerS'] >= 0
    assert e['camera']['mode'] == 'd455_local'
    assert s['files']['mission'].endswith('config/mission.yaml')
    assert len(s['drones']) >= 1 and s['selection']['value'] == ''


def test_overrides_and_camera_modes():
    s = hw_setup.mission_setup('task:=circle wave_seconds:=24 vision:=browser bogus:=1')
    assert s['effective']['task'] == 'circle' and s['effective']['waveSeconds'] == 24.0
    assert s['effective']['camera']['mode'] == 'webcam'
    assert s['launchArgs']['given'] == {'task': 'circle', 'wave_seconds': '24', 'vision': 'browser'}
    assert any('bogus' in w for w in s['warnings'])
    assert hw_setup.mission_setup('d455_port:=8091')['effective']['camera']['mode'] == 'd455_tcp'


def test_physical_marker_and_run_id_stay_distinct():
    s = hw_setup.mission_setup('')
    phys = {p['physical']: p for p in s['drones']}
    # pick the drone whose marker differs most from its file key, and select it FIRST by marker
    target = s['drones'][-1]
    other = s['drones'][0]
    sel = hw_setup.mission_setup(f"drones:=m{target['markerId']},m{other['markerId']}")
    sess = sel['selection']['session']
    assert sess[0] == {'runId': 'D1', 'markerId': target['markerId'], 'physical': target['physical']}
    assert sess[1] == {'runId': 'D2', 'markerId': other['markerId'], 'physical': other['physical']}
    # the calibration profile travels with the physical drone, never with the run id
    assert phys[target['physical']]['profile'] == target['profile']


def test_bad_selection_is_reported_not_raised():
    s = hw_setup.mission_setup('drones:=m99')
    assert s['selection']['error'] and 'marker' in s['selection']['error']


def test_reader_writes_nothing_and_restores_the_env():
    cfg_dir = hw_setup.CONFIG_DIR
    before = {f: os.path.getmtime(os.path.join(cfg_dir, f)) for f in os.listdir(cfg_dir)}
    env = os.environ.get('SWARM_HARDWARE_DRONES')
    hw_setup.mission_setup('drones:=m3')
    assert os.environ.get('SWARM_HARDWARE_DRONES') == env
    assert {f: os.path.getmtime(os.path.join(cfg_dir, f)) for f in os.listdir(cfg_dir)} == before
