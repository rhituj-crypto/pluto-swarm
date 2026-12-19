"""Dashboard start requests are validated with the repo's own rules and become one v4_mission.launch.py call."""
import json

import pytest

from pluto_dashboard_adapter.launch_inputs import InputError, build_plan, effective_config, options
import scenario as scenario_tool


def test_defaults_are_a_four_drone_circle_wave():
    p = build_plan({}, now=0, gazebo_available=False)
    assert p.argv[:4] == ['ros2', 'launch', 'swarm_v4', 'v4_mission.launch.py']
    for a in ('drones:=4', 'task:=circle', 'wave_seconds:=18', 'seed:=3', 'speed:=1x', 'gui:=false',
              'exit_on_end:=true'):
        assert a in p.argv
    assert p.config['droneIds'] == ['D1', 'D2', 'D3', 'D4']
    assert not any(a.startswith('faults_json') for a in p.argv)


def test_every_problem_is_reported_at_once():
    with pytest.raises(InputError) as e:
        build_plan({'drones': 11, 'speed': '5x', 'formation': 'square', 'seed': -1, 'waveSeconds': 0})
    msg = ' '.join(e.value.errors)
    assert len(e.value.errors) == 5
    for part in ('formation', 'drones', 'waveSeconds', 'seed', 'speed'):
        assert part in msg


def test_unknown_fields_and_bad_types_are_rejected():
    with pytest.raises(InputError) as e:
        build_plan({'drones': 'four', 'rm': '-rf'})
    assert any('unknown field' in x for x in e.value.errors)
    assert any('drones' in x for x in e.value.errors)


def test_scenario_adds_its_faults_and_launch_args():
    sc = scenario_tool.load('vision_occlusion_short_one')
    p = build_plan({'scenario': 'vision_occlusion_short_one', 'waveSeconds': 25}, gazebo_available=False)
    fj = [a for a in p.argv if a.startswith('faults_json:=')]
    assert json.loads(fj[0].split(':=', 1)[1]) == sc['faults']
    assert p.warnings == []
    p2 = build_plan({'scenario': 'preflight_hide_camera'}, gazebo_available=False)
    assert 'hide_camera:=true' in p2.argv


def test_scenario_validated_against_the_launched_drone_count():
    with pytest.raises(InputError) as e:
        build_plan({'scenario': 'vision_occlusion_short_one', 'drones': 2})
    assert any('drones must be 4..10' in x for x in e.value.errors)
    with pytest.raises(InputError):
        build_plan({'scenario': '../etc/passwd'})


def test_changed_settings_warn_that_fault_times_may_miss():
    p = build_plan({'scenario': 'vision_occlusion_short_one', 'seed': 9}, gazebo_available=False)
    assert p.warnings and 'seed' in p.warnings[0]


def test_effective_config_follows_the_launch_params_choice():
    plant = effective_config(4, gazebo_available=False)
    assert plant['paramsFile'].endswith('sim_mission.yaml') and plant['physics'] == 'plant'
    gz = effective_config(4, gazebo_available=True)
    assert gz['paramsFile'].endswith('sim_mission_gazebo.yaml') and gz['physics'] == 'gazebo'
    big = effective_config(8, gazebo_available=False)
    assert big['arena']['halfXM'] > plant['arena']['halfXM']
    assert plant['arena'] == {'halfXM': 1.5, 'halfYM': 1.5, 'maxZM': 2.22}
    assert plant['circle']['radiusM'] == 0.85 and plant['wave']['periodS'] == 6.0


def test_scenario_picker_lists_every_scenario_file():
    opts = options()
    assert [s['name'] for s in opts['scenarios']] == scenario_tool.names()
    occ = next(s for s in opts['scenarios'] if s['name'] == 'vision_occlusion_short_one')
    assert occ['valid'] and occ['faults'][0]['kind'] == 'marker_occlusion'
