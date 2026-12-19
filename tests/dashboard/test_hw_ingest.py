"""Hardware ingest (Step 3) with fixture messages: values land on the right run id, labels follow the data."""
import json

from pluto_dashboard_adapter.hw_fixture import FixtureFlight, feed, odom_msg
from pluto_dashboard_adapter.hw_ingest import HwIngest


class Wall:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


def tel(d, t, **kw):
    m = {'drone_id': d, 'stamp': t, 'armed': True, 'fw_armed': True, 'link_ok': True, 'link_rtt_s': 0.02,
         'battery_v_per_cell': 4.0, 'rc_sent': [1500, 1500, 1650, 1500], 'dry_run': False}
    m.update(kw)
    return json.dumps(m)


def test_telemetry_updates_only_its_own_drone():
    ing = HwIngest(wall=Wall())
    ing.on_telemetry('D2', tel('D2', 10.0, battery_v_per_cell=3.71, rc_sent=[1500, 1500, 1712, 1500], link_rtt_s=0.033))
    b = ing.take_batch()
    assert b['tel']['D1'] == [] and b['tel']['D3'] == []
    row = b['tel']['D2'][0]
    assert row[1] == 3.71 and row[3] == 1712 and row[4] == 33.0          # V/cell, throttle = rc_sent[2], rtt ms
    assert row[7] is True                                                # fw_armed (confirmed by the drone)


def test_estimate_and_command_are_separate_streams():
    ing = HwIngest(wall=Wall())
    ing.on_estimate('D3', odom_msg(5.0, (0.1, 0.2, 0.9)))
    f = FixtureFlight(markers=(3, 2, 1), epoch=0.0)
    for topic, kind, payload in f.tick(f.t_wave + 1):
        if topic == '/swarm/desired_trajectory':
            feed(ing, topic, kind, payload)
    b = ing.take_batch()
    assert b['est']['D3'][0][1:4] == [0.1, 0.2, 0.9] and b['est']['D1'] == []
    assert all(b['cmd'][d] for d in ('D1', 'D2', 'D3')) and b['cmd']['D4'] == []


def test_dry_run_label_and_pretend_arming():
    ing = HwIngest(wall=Wall())
    assert ing.snapshot()['dryRun'] is None                              # nothing reported yet = unknown
    ing.on_telemetry('D1', tel('D1', 1.0, armed=True, fw_armed=False, dry_run=True, rc_sent=None))
    s = ing.snapshot()
    row = ing.full_batch()['tel']['D1'][0]
    assert s['dryRun'] is True and row[6] is True and row[7] is False and row[3] is None   # no throttle was sent


def test_markers_from_detections_and_rates():
    w = Wall()
    ing = HwIngest(wall=w)
    for _ in range(10):
        ing.on_detections(json.dumps({'detections': [{'drone_id': 'D1', 'marker_id': 3}, {'drone_id': 'D2', 'marker_id': 2}]}))
    s = ing.snapshot()
    assert s['markers'] == {'D1': 3, 'D2': 2}
    assert s['detectionHz']['D1'] == 5.0 and s['detectionHz']['D3'] == 0.0
    w.t += 5
    assert ing.snapshot()['detectionHz']['D1'] == 0.0


def test_liftoff_only_from_executive_events():
    ing = HwIngest(wall=Wall())
    ing.on_estimate('D1', odom_msg(5.0, (0, 0, 1.0)))                    # a high estimate is NOT a lift-off
    assert ing.snapshot()['liftoff'] == {}
    ing.on_mission_status(json.dumps({'stamp': 20.0, 'phase': 'TAKEOFF', 'mission_t0': 10.0, 'events': [
        [6.5, 'SLOW_LIFTOFF', "['D2'] rose late with no early riser: slow lift-off, not a marker swap"],
        [9.0, 'ALTITUDE_REACHED', '']]}))
    s = ing.snapshot()
    assert list(s['liftoff']) == ['D2'] and s['liftoff']['D2']['t'] == 16.5 and s['atAltitude'] == 19.0
    codes = [e['code'] for e in ing.full_batch()['events']]
    assert 'SLOW_LIFTOFF' in codes and codes.count('SLOW_LIFTOFF') == 1


def test_preflight_rejection_reason_is_kept():
    ing = HwIngest(wall=Wall())
    ing.on_mission_status(json.dumps({'stamp': 3.0, 'phase': 'DONE', 'outcome': 'PREFLIGHT_REJECTED',
                                      'stop_reason': 'PREFLIGHT_START_SPACING D1-D2 0.31 m < 0.40 m', 'events': []}))
    ev = [e for e in ing.full_batch()['events'] if e['code'] == 'PREFLIGHT_REJECTED']
    assert len(ev) == 1 and 'START_SPACING' in ev[0]['message']
    assert ing.snapshot()['status']['mission']['stopReason'].startswith('PREFLIGHT_START_SPACING')


def test_topic_ages_and_missing_topics():
    w = Wall()
    ing = HwIngest(wall=w)
    ing.on_perception_status(json.dumps({'ready': False, 'reason': 'D455f tracker silent'}))
    w.t += 4.0
    s = ing.snapshot()
    assert s['ages']['perception'] == 4.0 and 'plant' not in s['ages']     # never received = absent, not zero
    assert s['status']['perception']['reason'] == 'D455f tracker silent'


def test_fixture_flight_through_the_ingest():
    ing = HwIngest(wall=Wall())
    f = FixtureFlight(markers=(3, 2, 1), epoch=100.0)
    t = 0.0
    while t < f.duration:
        for topic, kind, payload in f.tick(t):
            feed(ing, topic, kind, payload)
        for topic, kind, payload in f.slow(t):
            feed(ing, topic, kind, payload)
        t += 0.2
    b = ing.full_batch()
    s = ing.snapshot()
    assert s['markers'] == {'D1': 3, 'D2': 2, 'D3': 1}
    assert s['status']['mission']['outcome'] == 'COMPLETED'
    # per-drone battery differs by run id: D1 4.15, D2 4.10, D3 4.05 at rest
    assert [b['tel'][d][0][1] for d in ('D1', 'D2', 'D3')] == [4.15, 4.1, 4.05]
    assert {e['code'] for e in b['events']} >= {'MISSION_START', 'ARM_AFTER_PREFLIGHT', 'WAVE_STARTED', 'MISSION_END'}
