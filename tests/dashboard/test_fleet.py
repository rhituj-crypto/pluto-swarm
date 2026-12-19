"""Step 5 on TEST DATA (cal_fixture): calibration preview = tools/fit_hover_throttle.py, identity by physical drone,
insufficient data, reference conversion, export diff never written, Fleet Health flags with evidence."""
import copy
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

import pytest

from pluto_dashboard_adapter import cal_fixture, fleet
import fit_hover_throttle as FHT

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))


@pytest.fixture(scope='module')
def home(tmp_path_factory):
    h = tmp_path_factory.mktemp('calhome')
    cal_fixture.write_set(str(h / 'swarm_hw_logs'))
    return h


@pytest.fixture(scope='module')
def logs(home):
    return str(home / 'swarm_hw_logs')


def run_cli(home, *args):
    env = dict(os.environ, HOME=str(home), USERPROFILE=str(home))
    r = subprocess.run([sys.executable, os.path.join(REPO, 'tools', 'fit_hover_throttle.py'), *args],
                       capture_output=True, text=True, env=env, cwd=REPO, timeout=300)
    assert r.returncode == 0, r.stderr
    return r.stdout


def cli_fit(out, marker):
    m = re.search(rf'=== marker {marker}:.*?\n\s+(\d+) flights .*?, (\d+) of (\d+) seconds used.*?\n'
                  r'\s+fit: hover = (\d+) \+ (\d+) x \(4\.13 - V\)\s+residual sd (\d+) counts', out, re.S)
    assert m, out
    return tuple(int(x) for x in m.groups())


@pytest.mark.parametrize('physical, marker', [('D3', 3), ('D1', 2), ('D2', 1)])
def test_dashboard_fit_equals_the_fitting_tool(home, logs, physical, marker):
    cal = fleet.calibration(logs, physical)
    f = cal['fit']
    n, used, total, b, k, sd = cli_fit(run_cli(home, '--marker', str(marker)), marker)
    assert (f['flights'], f['samplesUsed'], f['samplesTotal'], f['hoverAt413'], f['countsPerVolt']) == (n, used, total, b, k)
    assert round(f['residualSd']) == sd
    assert cal['profile']['refV'] == 4.13 and f['hoverAtRef'] == f['hoverAt413']       # same reference: no conversion


def test_same_samples_as_the_tool(logs):
    """The dashboard's detail windows are exactly the tool's (V, need) windows, flight by flight."""
    for name in os.listdir(logs):
        p = os.path.join(logs, name)
        plain = FHT.flight_windows(p)
        detail = fleet.windows_detail(p)
        assert set(plain) == set(detail)
        for m in plain:
            assert plain[m] == [(r['v'], r['need']) for r in detail[m]]


def test_fit_recovers_the_fixture_truth_for_a_steady_drone(logs):
    f = fleet.calibration(logs, 'D2')['fit']             # marker 1: truth 1598 + 283
    assert abs(f['hoverAt413'] - 1598) <= 3 and abs(f['countsPerVolt'] - 283) <= 12


def test_too_few_samples_is_insufficient_data(logs):
    cal = fleet.calibration(logs, 'D4')                  # marker 4 flew once
    assert cal['status'] == 'insufficient' and cal['statusReason'].startswith('Insufficient data')
    assert cal['export']['available'] is False
    assert any('0.15 V' in w for w in cal['warnings']) and any('weak voltage coverage' in w for w in cal['warnings'])


def test_unknown_drone_is_an_error(logs):
    with pytest.raises(fleet.FleetError):
        fleet.calibration(logs, 'D9')


def test_selection_is_respected_and_reported(logs):
    full = fleet.calibration(logs, 'D3')
    pick = full['defaultFlights'][2:5]
    cal = fleet.calibration(logs, 'D3', selected=pick + ['live_20261128_100000', 'nope'])
    assert cal['usedFlights'] == pick and cal['fit']['flights'] == 3
    assert set(cal['rejectedSelection']) == {'live_20261128_100000', 'nope'}
    gated = next(c for c in full['candidates'] if c['id'] == 'live_20261128_100000')
    assert 'first log' in gated['excluded']                # fit_hover_throttle.MARKERS gate
    assert all(not c['id'].startswith('dry_') for c in full['candidates'])


def _swap_run_ids(src, dst, a='D1', b='D3'):
    shutil.copytree(src, dst)
    rec = os.path.join(dst, 'record.jsonl')
    text = open(rec, encoding='utf-8').read()
    text = text.replace(a, '@@').replace(b, a).replace('@@', b)
    open(rec, 'w', encoding='utf-8').write(text)


def test_take_off_order_cannot_move_samples_between_profiles(tmp_path, logs):
    """The same flight with run ids D1 <-> D3 swapped (as drones:=m3,m2,m1 vs m1,m2,m3 would number them) gives every
    physical drone exactly the same samples and fit."""
    a, b = tmp_path / 'a', tmp_path / 'b'
    for name in ('live_20261201_101000', 'live_20261202_101000', 'live_20261203_101000'):
        shutil.copytree(os.path.join(logs, name), a / name)
        _swap_run_ids(os.path.join(logs, name), b / name)
    for phys in ('D1', 'D2', 'D3'):
        ca, cb = fleet.calibration(str(a), phys), fleet.calibration(str(b), phys)
        key = lambda c: sorted((s['flight'], s['t'], s['v'], s['need']) for s in c['samples'])
        assert key(ca) == key(cb) and ca['fit']['hoverAt413'] == cb['fit']['hoverAt413']
        assert ca['markerId'] == cb['markerId'] == {'D1': 2, 'D2': 1, 'D3': 3}[phys]
    ra = {c['id']: c['runIds'] for c in fleet.calibration(str(a), 'D3')['candidates']}
    rb = {c['id']: c['runIds'] for c in fleet.calibration(str(b), 'D3')['candidates']}
    assert ra['live_20261201_101000'] == ['D1'] and rb['live_20261201_101000'] == ['D3']   # the swap really happened


def test_manifest_naming_another_drone_excludes_the_flight(tmp_path, logs):
    name = 'live_20261204_101000'                         # has a manifest
    shutil.copytree(os.path.join(logs, name), tmp_path / name)
    mp = tmp_path / name / 'manifest.json'
    man = json.loads(mp.read_text())
    for d in man['drones']:
        if d['markerId'] == 3:
            d['physical'] = 'D1'
    mp.write_text(json.dumps(man))
    c = next(c for c in fleet.calibration(str(tmp_path), 'D3')['candidates'] if c['id'] == name)
    assert c['excluded'] and 'manifest' in c['excluded'] and 'D1' in c['excluded']


def test_reference_voltage_is_converted_to_the_profile(logs, monkeypatch):
    real = fleet.profiles

    def patched():
        p = copy.deepcopy(real())
        p['D3']['hover_ref_v_per_cell'] = 4.00
        return p
    base = fleet.calibration(logs, 'D3')['fit']
    monkeypatch.setattr(fleet, 'profiles', patched)
    cal = fleet.calibration(logs, 'D3')
    f = cal['fit']
    assert f['refV'] == 4.0 and f['hoverAt413'] == base['hoverAt413']
    assert f['hoverAtRef'] == round(base['hoverAt413'] + base['countsPerVolt'] * (4.13 - 4.00))
    assert any('converted to the profile reference' in w for w in cal['warnings'])
    # same physical line (within rounding) wherever the cap does not bind
    cand = dict((v, c) for v, c in f['curveCandidate'])
    old = dict((v, c) for v, c in base['curveCandidate'])
    assert all(abs(cand[v] - old[v]) <= 1.0 for v in cand if 3.95 <= v <= 4.25)


def test_export_is_a_diff_of_one_entry_and_nothing_is_written(logs):
    path = fleet.HARDWARE_YAML
    before = hashlib.sha256(open(path, 'rb').read()).hexdigest()
    cal = fleet.calibration(logs, 'D3')
    ex = cal['export']
    assert ex['available'] and ex['file'] == 'src/swarm_v4/config/hardware.yaml'
    plus = [ln for ln in ex['diff'].splitlines() if ln.startswith('+') and not ln.startswith('+++')]
    minus = [ln for ln in ex['diff'].splitlines() if ln.startswith('-') and not ln.startswith('---')]
    f = cal['fit']
    assert any(f'hover_throttle: {f["hoverAtRef"]}' in ln for ln in plus)
    assert any(f'hover_counts_per_volt: {f["countsPerVolt"]}' in ln for ln in plus)
    assert any('PROPOSED' in ln for ln in plus) and len(minus) <= 2
    assert all('D3' in ln or 'hover' in ln or 'PROPOSED' in ln for ln in plus + minus)
    assert hashlib.sha256(open(path, 'rb').read()).hexdigest() == before
    assert not [n for n in os.listdir(os.path.dirname(path)) if '.bak_fit_' in n and n.endswith(tuple('0123456789'))
                and os.path.getmtime(os.path.join(os.path.dirname(path), n)) > os.path.getmtime(path) + 1]


@pytest.fixture(scope='module')
def health(logs):
    return {d['physical']: d for d in fleet.fleet_health(logs)['drones']}


def metric(health, phys, key):
    return next(m for m in health[phys]['metrics'] if m['key'] == key)


def test_health_watch_flags_name_metric_baseline_and_flights(health, logs):
    m = metric(health, 'D3', 'hoverEffort')
    assert m['status'] == 'watch' and health['D3']['groups']['aircraft'] == 'watch'
    trig = {t['flight']: t for t in m['triggers']}
    assert set(trig) == {'live_20261204_101000', 'live_20261204_151000'}
    for t in trig.values():
        assert t['baselineFlights'] and t['flight'] not in t['baselineFlights']
        assert abs(t['value'] - t['baselineMedian']) > t['band']
        assert t['runId'] in ('D1', 'D2', 'D3') and t['at'] is not None
        # evidence: the time lies inside that flight's recording, and that run id is marker 3 there
        lines = [json.loads(x) for x in open(os.path.join(logs, t['flight'], 'record.jsonl'), encoding='utf-8')]
        ts = [x['t'] for x in lines]
        assert min(ts) <= t['at'] <= max(ts)
        dets = {q['drone_id']: q['marker_id'] for x in lines if x['topic'] == '/swarm/perception/detections'
                for q in x['data']['detections']}
        assert dets[t['runId']] == 3
    assert metric(health, 'D3', 'takeoffS')['status'] == 'watch'
    assert m['baseline']['rule'] and m['what']


def test_link_trend_is_kept_apart_from_aircraft_health(health):
    assert metric(health, 'D2', 'linkDropsPerMin')['status'] == 'watch'
    assert health['D2']['groups']['link'] == 'watch' and health['D2']['groups']['aircraft'] == 'typical'
    assert all(m['status'] == 'typical' for m in health['D1']['metrics'])


def test_health_insufficient_data_and_limitations(health, logs):
    assert all(m['status'] == 'insufficient' for m in health['D4']['metrics'])
    texts = ' '.join(l['text'] for d in health.values() for l in d['limitations'])
    assert 'battery pack IDs and maintenance notes are not recorded' in texts
    assert 'no manifest' in texts
    assert any('predate' in l['text'] for l in health['D3']['limitations'])
    h = fleet.fleet_health(logs)
    assert h['unmapped'] and h['unmapped'][0]['marker'] == 0
    assert all(not f.startswith('dry_') for d in h['drones'] for f in d['flightIds'])


def test_fleet_module_never_writes():
    src = open(fleet.__file__, encoding='utf-8').read()
    assert 'write_entry' not in src.replace('never calls write_entry', '')


def test_calibration_and_health_endpoints_are_get_only(logs, tmp_path):
    from test_hw_server import get, start
    ad, srv = start(tmp_path, feed='none', log_dir=logs)
    port = srv.server_address[1]
    try:
        code, ctype, body = get(port, '/hw/api/calibration?drone=D3')
        cal = json.loads(body)
        assert code == 200 and cal['physical'] == 'D3' and cal['fit']['countsPerVolt'] > 0
        code, _, body = get(port, '/hw/api/calibration?drone=D3&flights=' + ','.join(cal['defaultFlights'][:2]))
        assert code == 200 and json.loads(body)['usedFlights'] == cal['defaultFlights'][:2]
        assert get(port, '/hw/api/calibration?drone=D9')[0] == 404
        assert get(port, '/hw/api/calibration?drone=D3&last=0')[0] == 400
        code, _, body = get(port, '/hw/api/health')
        assert code == 200 and {d['physical'] for d in json.loads(body)['drones']} == {'D1', 'D2', 'D3', 'D4'}
        for path in ('/hw/api/calibration?drone=D3', '/hw/api/health'):
            for method in ('POST', 'PUT', 'DELETE'):
                assert get(port, path, method)[0] == 405
    finally:
        srv.shutdown()
        ad.close()
