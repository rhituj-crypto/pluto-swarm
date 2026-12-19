"""Previous Flights (Step 4) on TEST DATA recordings in the hw_recorder_node format (no real flight logs here)."""
import os

import pytest

from pluto_dashboard_adapter import flights
from pluto_dashboard_adapter.hw_fixture import write_recording


@pytest.fixture()
def logs(tmp_path):
    write_recording(str(tmp_path / 'live_20261205_101500'), with_cmd=True, with_manifest=True, markers=(3, 2, 1))
    write_recording(str(tmp_path / 'dry_20261120_090000'), with_cmd=False, with_detections=False, markers=(2, 1),
                    dry_run=True, gap=(20.0, 23.0))
    write_recording(str(tmp_path / 'live_20261201_120000'), truncate_at_s=15.0, markers=(2, 3))
    os.makedirs(tmp_path / 'not_a_run')                                         # ignored: no record, no report
    return tmp_path


def entry(lst, name):
    return next(f for f in lst['flights'] if f['id'] == name)


def test_library_lists_runs_newest_first(logs):
    lst = flights.list_flights(str(logs))
    assert [f['id'] for f in lst['flights']] == ['live_20261205_101500', 'live_20261201_120000', 'dry_20261120_090000']
    full = entry(lst, 'live_20261205_101500')
    assert full['date'] == '2026-12-05 10:15:00' and full['mission'] == 'line' and full['droneCount'] == 3
    assert full['outcome'] == 'COMPLETED' and full['outcomeSource'] == 'report' and full['complete']
    assert full['has']['command'] and full['has']['video'] is False and full['durationSource'].startswith('report')


def test_old_recording_without_command(logs):
    old = entry(flights.list_flights(str(logs)), 'dry_20261120_090000')
    assert old['has']['command'] is False and old['has']['estimate'] and old['dryRun'] is True
    f = flights.load_flight(str(logs), 'dry_20261120_090000')
    assert all(v == [] for v in f['batch']['cmd'].values())                     # never rebuilt from YAML
    assert f['batch']['est']['D1'] and f['batch']['tel']['D2']


def test_incomplete_run_is_listed_with_reasons(logs):
    inc = entry(flights.list_flights(str(logs)), 'live_20261201_120000')
    assert inc['complete'] is False and inc['outcome'] is None and inc['durationSource'].startswith('record')
    assert any('no mission report' in r for r in inc['incomplete'])
    assert any('damaged line' in r for r in inc['incomplete'])
    assert any('not closed' in r for r in inc['incomplete'])
    f = flights.load_flight(str(logs), 'live_20261201_120000')
    assert f['batch']['est']['D1']                                              # what exists is replayed


def test_mapping_sources(logs):
    m = {x['runId']: x for x in flights.load_flight(str(logs), 'live_20261205_101500')['mapping']}
    assert m['D1']['markerId'] == 3 and m['D1']['physical'] == 'P3' and m['D1']['certain']
    assert m['D1']['markerSource'] == 'manifest'
    m = {x['runId']: x for x in flights.load_flight(str(logs), 'live_20261201_120000')['mapping']}
    assert m['D1']['markerId'] == 2 and m['D1']['markerSource'] == 'detections' and not m['D1']['certain']
    assert m['D1']['physicalSource'] in (None, "today's hardware.yaml (uncertain)")
    m = {x['runId']: x for x in flights.load_flight(str(logs), 'dry_20261120_090000')['mapping']}
    assert m['D1']['markerId'] is None and m['D1']['markerSource'] is None and not m['D1']['certain']


def test_gap_stays_a_gap(logs):
    f = flights.load_flight(str(logs), 'dry_20261120_090000')
    t = [r[0] for r in f['batch']['est']['D1']]
    t0 = f['batch']['t0']
    gaps = [b - a for a, b in zip(t, t[1:])]
    assert max(gaps) > 2.5                                                     # the 3 s recorder gap is not filled
    assert not any(20.2 < (x - t0) < 22.8 for x in t)


def test_report_events_are_merged_once(logs):
    f = flights.load_flight(str(logs), 'live_20261205_101500')
    codes = [e['code'] for e in f['batch']['events']]
    assert codes.count('MISSION_START') == 1 and codes.count('MISSION_END') == 1
    assert f['liftoff'].get('D2', {}).get('kind') == 'SLOW_LIFTOFF'


def test_settings_recorded_with_the_run(logs):
    f = flights.load_flight(str(logs), 'live_20261205_101500')
    assert f['settings']['manifest']['code']['revision'] == 'fixture000'
    assert f['settings']['report']['outcome'] == 'COMPLETED'
    old = flights.load_flight(str(logs), 'dry_20261120_090000')
    assert old['settings']['manifest'] is None and old['settings']['recorderConfig']['tasks'] == ['line']


def test_read_only_and_path_safety(logs):
    before = {(r, tuple(sorted(fs))) for r, _, fs in os.walk(logs)}
    mt = {os.path.join(r, f): os.path.getmtime(os.path.join(r, f)) for r, _, fs in os.walk(logs) for f in fs}
    flights.list_flights(str(logs))
    for name in ('live_20261205_101500', 'dry_20261120_090000', 'live_20261201_120000'):
        flights.load_flight(str(logs), name)
    assert {(r, tuple(sorted(fs))) for r, _, fs in os.walk(logs)} == before
    assert {p: os.path.getmtime(p) for p in mt} == mt
    for bad in ('..', '../x', 'a/b', '', 'not_there'):
        with pytest.raises(flights.FlightError):
            flights.load_flight(str(logs), bad)


def test_missing_log_dir(tmp_path):
    lst = flights.list_flights(str(tmp_path / 'nope'))
    assert lst['exists'] is False and lst['flights'] == []
