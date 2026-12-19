"""Hardware Run panel (tag hwrun): request validation, safety refusals, stop guard, and the --control HTTP routes.
No ROS, no drones: the launch process start is replaced, so nothing is ever launched here."""
import json
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from pluto_dashboard_adapter import hw_control
from pluto_dashboard_adapter.hw_control import FLY_WORD, HwControl
from pluto_dashboard_adapter.hw_ingest import HwIngest
from pluto_dashboard_adapter.hw_server import HwAdapter, make_handler

KNOWN = [2, 1, 3, 4]


class FakeLand:
    error = None

    def __init__(self):
        self.calls = []

    def land(self, reason):
        self.calls.append(reason)
        return True

    def close(self):
        pass


@pytest.fixture()
def ctl(monkeypatch, tmp_path):
    monkeypatch.setattr(hw_control, 'LandPublisher', lambda domain: FakeLand())
    c = HwControl(42, HwIngest(), console_dir=str(tmp_path))
    started = []

    def fake_start(run_id, argv, env, cwd, console_path=None):
        started.append((argv, env))
        c.process.run_id, c.process.argv, c.process.state = run_id, argv, 'starting'

    monkeypatch.setattr(c.process, 'start', fake_start)
    c.started = started
    ok_checks = {'trackerRunning': True, 'trackerAgeS': 60.0, 'trackerMaxAgeS': 1200, 'otherLaunchPids': [],
                 'simulationPids': [], 'launchAvailable': True, 'launchReason': '', 'landAvailable': True,
                 'landReason': None}
    c.fake_checks = dict(ok_checks)
    monkeypatch.setattr(c, 'checks', lambda: dict(c.fake_checks))
    return c


def test_build_dry_run_default_and_dry_run_last(ctl):
    argv, errs, norm = ctl.build({'markers': [3, 2], 'task': 'line', 'waveSeconds': 18}, KNOWN)
    assert not errs and norm['dryRun'] is True
    assert argv == ['ros2', 'launch', 'swarm_v4', 'hardware_mission.launch.py', 'drones:=m3,m2', 'task:=line',
                    'wave_seconds:=18', 'dry_run:=true']


@pytest.mark.parametrize('req,needle', [
    ({'markers': [], 'task': 'line'}, 'pick at least one drone'),
    ({'markers': [3, 3], 'task': 'line'}, 'picked twice'),
    ({'markers': [9, 2], 'task': 'line'}, 'not in hardware.yaml'),
    ({'markers': [3], 'task': 'line'}, 'use task hover'),
    ({'markers': [3, 2], 'task': 'hover'}, 'hover is for ONE drone'),
    ({'markers': [3, 2], 'task': 'spiral'}, 'task must be one of'),
    ({'markers': [3, 2], 'task': 'line', 'waveSeconds': 500}, 'wave seconds'),
    ({'markers': [3, 2], 'task': 'line', 'dryRun': False}, f'type {FLY_WORD}'),
    ({'markers': [3, 2], 'task': 'line', 'dryRun': False, 'confirm': 'yes'}, f'type {FLY_WORD}'),
])
def test_build_rejects(ctl, req, needle):
    _, errs, _ = ctl.build(req, KNOWN)
    assert any(needle in e for e in errs), errs


def test_real_flight_needs_fly_word_and_sets_dry_run_false(ctl):
    code, body = ctl.launch({'markers': [3, 2], 'task': 'circle', 'waveSeconds': 30, 'dryRun': False,
                             'confirm': 'fly'}, KNOWN)
    assert code == 200, body
    argv, env = ctl.started[-1]
    assert argv[-1] == 'dry_run:=false' and env['ROS_DOMAIN_ID'] == '42'


def test_launch_refusals(ctl):
    real = {'markers': [3, 2], 'task': 'line', 'dryRun': False, 'confirm': FLY_WORD}
    ctl.fake_checks['trackerRunning'] = False
    code, body = ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)
    assert code == 400 and any('tracker is not running' in e for e in body['errors'])
    ctl.fake_checks.update(trackerRunning=True, trackerAgeS=1500.0)
    assert ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)[0] == 200        # old tracker: dry run allowed
    ctl.process.state = 'idle'
    code, body = ctl.launch(real, KNOWN)
    assert code == 400 and any('min old' in e for e in body['errors'])             # ... but not a real flight
    ctl.fake_checks.update(trackerAgeS=60.0, simulationPids=[123])
    code, body = ctl.launch(real, KNOWN)
    assert code == 400 and any('simulation is running' in e for e in body['errors'])
    ctl.fake_checks.update(simulationPids=[], otherLaunchPids=[77])
    code, body = ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)
    assert code == 400 and any('another hardware launch' in e for e in body['errors'])
    assert len(ctl.started) == 1


def test_second_launch_while_active_is_refused(ctl):
    assert ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)[0] == 200
    assert ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)[0] == 409


def test_stop_refused_while_armed_in_real_flight_unless_forced(ctl, monkeypatch):
    assert ctl.launch({'markers': [3, 2], 'task': 'line'}, KNOWN)[0] == 200
    stopped = []
    monkeypatch.setattr(ctl.process, 'stop', lambda wait=False: stopped.append(1) or True)
    monkeypatch.setattr(ctl, 'flight_state', lambda: ('WAVE', ['D1'], False))
    code, body = ctl.stop({})
    assert code == 409 and body['needsForce'] and not stopped
    assert ctl.stop({'force': True})[0] == 200 and stopped
    monkeypatch.setattr(ctl, 'flight_state', lambda: ('TAKEOFF', ['D1'], True))   # dry run: armed is pretended
    assert ctl.stop({})[0] == 200


def test_land_and_actions(ctl):
    assert ctl.land()[0] == 200
    assert ctl.land_pub.calls == ['OPERATOR_LAND_DASHBOARD']
    assert 'LAND' in ctl.state()['actions'][-1]['text']


def test_ingest_control_view_armed():
    ing = HwIngest()
    tel = lambda fw, armed, dry: json.dumps({'stamp': 10.0, 'fw_armed': fw, 'armed': armed, 'dry_run': dry})
    ing.on_telemetry('D1', tel(True, True, False))
    ing.on_telemetry('D2', tel(False, False, False))
    assert ing.control_view()['armed'] == ['D1']
    ing2 = HwIngest()
    ing2.on_telemetry('D1', tel(None, True, True))                 # dry run: bridge pretends
    assert ing2.control_view()['armed'] == []


# ---------------------------------------------------------------- HTTP
def _serve(ad):
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(ad))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv, srv.server_address[1]


def _req(port, path, body=None):
    req = urllib.request.Request(f'http://127.0.0.1:{port}{path}', method='POST' if body is not None else 'GET',
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_without_control_the_adapter_stays_read_only(tmp_path):
    ad = HwAdapter(domain_id=42, feed='none', launch_args='', log_dir=str(tmp_path), webcam_url='http://x',
                   tracker_preview_url='http://x', origins=[])
    srv, port = _serve(ad)
    try:
        assert _req(port, '/hw/api/run')[0] == 404
        assert _req(port, '/hw/api/run/launch', {'markers': [3, 2], 'task': 'line'})[0] == 405
        assert _req(port, '/hw/api/run/kill', {})[0] == 405
        assert _req(port, '/hw/api/state')[1]['readOnly'] is True
    finally:
        ad.close()
        srv.shutdown()


def test_control_routes(tmp_path, monkeypatch, ctl):
    ad = HwAdapter(domain_id=42, feed='none', launch_args='', log_dir=str(tmp_path), webcam_url='http://x',
                   tracker_preview_url='http://x', origins=[])
    ad.control = ctl                                                    # the --control object, with fakes
    monkeypatch.setattr(ad, 'known_markers', lambda: KNOWN)
    srv, port = _serve(ad)
    try:
        assert _req(port, '/hw/api/state')[1]['readOnly'] is False
        code, st = _req(port, '/hw/api/run')
        assert code == 200 and st['process']['state'] == 'idle' and st['flyWord'] == FLY_WORD
        code, body = _req(port, '/hw/api/run/launch', {'markers': [3, 2], 'task': 'line', 'waveSeconds': 18})
        assert code == 200 and ctl.started[-1][0][-1] == 'dry_run:=true'
        assert _req(port, '/hw/api/run/land', {})[0] == 200
        assert _req(port, '/hw/api/run/nope', {})[0] == 404
    finally:
        ad.control = None
        ad.close()
        srv.shutdown()
