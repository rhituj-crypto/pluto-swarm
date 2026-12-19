"""Adapter end to end on the SYNTHETIC test feed (no ROS): HTTP API, WebSocket stream, states, stop + clean restart.
The real simulator path differs only in the launch command and rclpy; run it with ROS (see dashboard/README.md)."""
import base64
import json
import os
import socket
import threading
import time
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from pluto_dashboard_adapter.server import Adapter, make_handler
from pluto_dashboard_adapter.websocket import OP_TEXT, encode_frame


@pytest.fixture()
def server(tmp_path):
    ad = Adapter(88, True, True, str(tmp_path), ['http://127.0.0.1:5173'])
    srv = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(ad))
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield ad, srv.server_address[1]
    ad.close()
    srv.shutdown()


def call(port, path, body=None, origin=None):
    req = urllib.request.Request(f'http://127.0.0.1:{port}{path}', method='POST' if body is not None else 'GET',
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={'Content-Type': 'application/json', **({'Origin': origin} if origin else {})})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


class WS:
    def __init__(self, port):
        self.s = socket.create_connection(('127.0.0.1', port), timeout=10)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f'GET /ws HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
                        f'Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n').encode())
        head = b''
        while b'\r\n\r\n' not in head:
            head += self.s.recv(1)
        assert b' 101 ' in head
        self.msgs = []

    def _exact(self, n):
        b = b''
        while len(b) < n:
            c = self.s.recv(n - len(b))
            if not c:
                raise ConnectionError
            b += c
        return b

    def recv(self):
        b0, b1 = self._exact(2)
        n = b1 & 0x7F
        if n == 126:
            n = int.from_bytes(self._exact(2), 'big')
        elif n == 127:
            n = int.from_bytes(self._exact(8), 'big')
        m = json.loads(self._exact(n))
        self.msgs.append(m)
        return m

    def until(self, pred, timeout=60):
        t = time.time()
        while time.time() - t < timeout:
            m = self.recv()
            if pred(m):
                return m
        raise TimeoutError

    def close(self):
        head = bytearray(encode_frame(b'', 0x8))
        head[1] |= 0x80
        self.s.sendall(bytes(head) + b'\0\0\0\0')
        self.s.close()


def test_state_lists_scenarios_and_rejects_bad_input(server):
    ad, port = server
    code, st = call(port, '/api/state')
    assert code == 200 and st['adapter']['feed'] == 'test' and st['adapter']['domainId'] == 88
    assert any(s['name'] == 'vision_occlusion_short_one' for s in st['options']['scenarios'])
    code, r = call(port, '/api/start', {'drones': 0})
    assert code == 400 and r['errors']
    code, r = call(port, '/api/start', {}, origin='http://evil.example')
    assert code == 403
    code, r = call(port, '/api/stop', {})
    assert code == 409


def test_run_streams_samples_and_completes_then_restart_is_clean(server):
    ad, port = server
    ws = WS(port)
    assert ws.recv()['type'] == 'hello'
    code, r = call(port, '/api/start', {'waveSeconds': 15, 'speed': '2x',
                                        'scenario': 'vision_occlusion_short_one'}, origin='http://127.0.0.1:5173')
    assert code == 200, r
    run1 = r['run']['runId']
    ws.until(lambda m: m['type'] == 'run' and m['runId'] == run1)
    ws.until(lambda m: m['type'] == 'process' and m['state'] == 'running')
    batch = ws.until(lambda m: m['type'] == 'batch' and m['gt']['D1'])
    assert batch['runId'] == run1 and len(batch['gt']['D1'][0]) == 4
    code, r = call(port, '/api/start', {}, origin='http://127.0.0.1:5173')
    assert code == 409                                           # one run at a time
    done = ws.until(lambda m: m['type'] == 'process' and m['state'] in ('completed', 'failed'), timeout=60)
    assert done['state'] == 'completed', done
    events = [e for m in ws.msgs if m['type'] == 'batch' for e in m['events']]
    codes = [e['code'] for e in events]
    assert 'WAVE_STARTED' in codes and 'MISSION_END' in codes
    occ = [e for e in events if e['code'] == 'ESTIMATOR_PREDICTED']
    sched = [e for e in events if e['code'] == 'SCHEDULED_MARKER_OCCLUSION']
    assert occ and occ[0]['droneId'] == 'D2' and abs(occ[0]['t'] - sched[0]['t']) < 0.2

    # second run: new run id, and a fresh browser gets only the new run's data
    code, r = call(port, '/api/start', {'waveSeconds': 2, 'speed': '2x', 'seed': 5}, origin='http://127.0.0.1:5173')
    assert code == 200
    run2 = r['run']['runId']
    assert run2 != run1
    ws.until(lambda m: m['type'] == 'process' and m['state'] == 'running' and m['runId'] == run2)
    code, r = call(port, '/api/stop', {}, origin='http://127.0.0.1:5173')
    assert code == 200
    stopped = ws.until(lambda m: m['type'] == 'process' and m['state'] == 'stopped', timeout=30)
    assert stopped['runId'] == run2
    ws.close()
    fresh = WS(port)
    hello = fresh.recv()
    assert hello['process']['state'] == 'stopped'
    run = fresh.recv()
    full = fresh.recv()
    assert run['runId'] == run2 and full['runId'] == run2
    assert not any(e['code'] == 'SCHEDULED_MARKER_OCCLUSION' for e in full['events'])
    fresh.close()
