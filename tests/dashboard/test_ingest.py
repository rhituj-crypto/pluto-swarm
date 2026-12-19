"""Simulator messages -> timestamped samples and timeline events (message shapes as published in this checkout)."""
import json
from types import SimpleNamespace as NS

from pluto_dashboard_adapter.ingest import RunIngest
from pluto_dashboard_adapter.testfeed import _odom, _stamp, _traj

IDS = ['D1', 'D2']


def ing(faults=None):
    return RunIngest('r1', IDS, faults)


def test_truth_estimate_and_command_stay_separate_and_stamped():
    r = ing()
    r.on_clock(NS(clock=_stamp(10.0)))
    r.on_ground_truth('D1', _odom(10.0, (1.0, 2.0, 0.9)))
    r.on_estimate('D1', _odom(10.03, (1.01, 2.0, 0.92), sigma=0.01))
    r.on_reference(_traj(10.03, IDS, {'D1': (1.0, 2.0, 1.0), 'D2': (0, 0, 1.0)}))
    b = r.take_batch()
    assert b['gt']['D1'] == [[10.0, 1.0, 2.0, 0.9]]
    assert b['est']['D1'] == [[10.03, 1.01, 2.0, 0.92, 0.01]]
    assert b['cmd']['D1'] == [[10.03, 1.0, 2.0, 1.0]] and b['cmd']['D2'][0][3] == 1.0
    assert b['t0'] == 10.0 and b['clock'] == 10.0
    assert r.take_batch() is None                        # nothing new


def test_decimation_keeps_25_hz_and_rejects_wrong_frames():
    r = ing()
    for i in range(10):                                  # 100 Hz for 0.1 s
        r.on_ground_truth('D1', _odom(1.0 + i * 0.01, (0, 0, 1)))
    assert len(r.take_batch()['gt']['D1']) == 3          # 1.00, 1.04, 1.08
    bad = _odom(2.0, (0, 0, 1))
    bad.child_frame_id = 'base_link'
    r.on_ground_truth('D1', bad)
    r.on_ground_truth('D9', _odom(2.0, (0, 0, 1)))       # unknown drone
    assert r.take_batch() is None


def test_estimator_status_change_becomes_a_tracking_event():
    r = ing()
    h = lambda t, s, age: json.dumps({'status': s, 'age_s': {'xy': age, 'cam1': age, 'baro': 0.02},
                                       'max_pos_sigma_m': 0.01, 'predicted_to_s': t})
    r.on_health('D2', h(5.0, 'TRACKING', 0.03))
    r.on_health('D2', h(5.5, 'PREDICTED', 0.25))
    r.on_health('D2', h(6.0, 'TRACKING', 0.03))
    b = r.take_batch()
    codes = [(e['code'], e['severity'], e.get('droneId')) for e in b['events']]
    assert codes == [('ESTIMATOR_PREDICTED', 'warning', 'D2'), ('TRACKING_RESTORED', 'info', 'D2')]
    assert b['health']['D2'][1][1:3] == ['PREDICTED', 250.0]       # status, camera xy age in ms


def test_mission_events_are_absolute_deduplicated_and_faults_scheduled():
    r = ing([{'kind': 'marker_occlusion', 'drone': 'D2', 't0': 28.0, 't1': 28.5}])
    st = lambda stamp, phase, events: json.dumps({'phase': phase, 'mission_t0': 100.0, 'stamp': stamp,
                                                   'outcome': 'RUNNING', 'events': events})
    ev = [[0.0, 'MISSION_START', ''], [21.0, 'WAVE_STARTED', 'circle']]
    r.on_mission_status(st(121.0, 'WAVE', ev))
    r.on_mission_status(st(121.1, 'WAVE', ev))                     # same events again: no duplicates
    b = r.take_batch()
    by = {e['code']: e for e in b['events']}
    assert by['WAVE_STARTED']['t'] == 121.0 and by['MISSION_START']['t'] == 100.0
    assert by['SCHEDULED_MARKER_OCCLUSION']['t'] == 128.0 and by['SCHEDULED_MARKER_OCCLUSION']['durationS'] == 0.5
    assert [e['code'] for e in b['events']].count('WAVE_STARTED') == 1
    assert by['PHASE']['phase'] == 'WAVE'


def test_mission_end_outcome_is_reported_once_done():
    r = ing()
    r.on_mission_status(json.dumps({'phase': 'LAND', 'stamp': 1.0, 'outcome': 'RUNNING', 'events': []}))
    assert r.mission_outcome() is None
    r.on_mission_status(json.dumps({'phase': 'DONE', 'stamp': 2.0, 'outcome': 'COMPLETED', 'stop_reason': None,
                                    'events': [[50.0, 'MISSION_END', 'COMPLETED ']]}))
    assert r.mission_outcome() == ('COMPLETED', None)


def test_supervisor_faults_cumulative_list_is_deduplicated():
    r = ing()
    f1 = [12.5, 'D1', 'PERCEPTION_GAP', 'HOLD', 'no camera 0.6 s']
    r.on_supervisor_status(json.dumps({'stamp': 12.0, 'swarm_mode': 'CONTINUE', 'faults': []}))
    r.on_supervisor_status(json.dumps({'stamp': 12.6, 'swarm_mode': 'HOLD', 'faults': [f1]}))
    r.on_supervisor_status(json.dumps({'stamp': 12.7, 'swarm_mode': 'HOLD', 'faults': [f1]}))
    ev = r.take_batch()['events']
    assert [(e['code'], e['severity']) for e in ev] == [('SWARM_HOLD', 'warning'), ('PERCEPTION_GAP', 'fault')]


def test_link_flag_and_plant_and_metrics_keep_their_meaning():
    r = ing()
    r.on_clock(NS(clock=_stamp(3.0)))
    r.on_telemetry('D1', json.dumps({'stamp': 3.0, 'link_ok': True}))
    r.on_telemetry('D1', json.dumps({'stamp': 3.1, 'link_ok': False}))
    r.on_plant_status(json.dumps({'sim_time_s': 3.0, 'rc_transport_ms_mean': 30.5, 'rc_transport_ms_max': 44.0,
                                  'achieved_real_time_factor': 0.9}))
    r.on_metrics(json.dumps({'tracking_rmse_m': 0.03, 'gcs_rmse_m': 0.01, 'minimum_true_separation_m': 0.7}))
    b = r.take_batch()
    assert b['link']['D1'] == [[3.0, True], [3.1, False]]
    assert b['events'][0]['code'] == 'RC_LINK_LOST'
    assert b['plant'][0][1]['rcTransportMeanMs'] == 30.5
    assert b['metrics'][0] == [3.0, {'trackingRmseM': 0.03, 'maxPositionErrorM': None, 'gcsRmseM': 0.01,
                                     'minSeparationM': 0.7, 'trackedSamples': None, 'phase': None}]


def test_full_batch_replays_the_whole_run():
    r = ing()
    for i in range(5):
        r.on_ground_truth('D1', _odom(i * 0.1, (0, 0, i)))
        r.take_batch()
    assert len(r.full_batch()['gt']['D1']) == 5
