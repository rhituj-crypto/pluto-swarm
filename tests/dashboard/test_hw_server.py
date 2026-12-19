"""Read-only hardware adapter end to end on TEST DATA (fixture feed / no ROS): API, WebSocket, relays, 405s."""
import base64
import json
import os
import socket
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from pluto_dashboard_adapter.hw_fixture import write_recording
from pluto_dashboard_adapter.hw_server import HwAdapter, make_handler


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def serve(handler_cls):
    srv = ThreadingHTTPServer(('127.0.0.1', 0), handler_cls)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def start(tmp_path, feed='fixture', **kw):
    args = dict(domain_id=42, feed=feed, launch_args='drones:=m3,m2,m1', log_dir=str(tmp_path),
                webcam_url=f'http://127.0.0.1:{free_port()}', tracker_preview_url=f'http://127.0.0.1:{free_port()}',
                origins=['http://127.0.0.1:5173'], fixture_kwargs={'markers': [3, 2, 1]})
    args.update(kw)
    ad = HwAdapter(**args)
    return ad, serve(make_handler(ad))


def get(port, path, method='GET'):
    req = urllib.request.Request(f'http://127.0.0.1:{port}{path}', method=method,
                                 data=b'{}' if method != 'GET' else None, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return r.status, r.headers.get('Content-Type'), r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.headers.get('Content-Type'), e.read()


class WS:
    def __init__(self, port, path='/hw/ws'):
        self.s = socket.create_connection(('127.0.0.1', port), timeout=10)
        key = base64.b64encode(os.urandom(16)).decode()
        self.s.sendall((f'GET {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\nConnection: Upgrade'
                        f'\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n').encode())
        head = b''
        while b'\r\n\r\n' not in head:
            head += self.s.recv(1)
        assert b' 101 ' in head

    def _exact(self, n):
        b = b''
        while len(b) < n:
            c = self.s.recv(n - len(b))
            if not c:
                raise ConnectionError
            b += c
        return b

    def recv(self):
        _b0, b1 = self._exact(2)
        n = b1 & 0x7F
        if n == 126:
            n = int.from_bytes(self._exact(2), 'big')
        elif n == 127:
            n = int.from_bytes(self._exact(8), 'big')
        return json.loads(self._exact(n))

    def until(self, pred, timeout=20):
        t = time.time()
        while time.time() - t < timeout:
            m = self.recv()
            if pred(m):
                return m
        raise TimeoutError


@pytest.fixture()
def fixture_server(tmp_path):
    ad, srv = start(tmp_path)
    yield ad, srv.server_address[1]
    ad.close()
    srv.shutdown()


def test_state_setup_and_stream_on_fixture(fixture_server):
    ad, port = fixture_server
    code, _, body = get(port, '/hw/api/state')
    st = json.loads(body)
    assert code == 200 and st['feed'] == 'fixture' and st['readOnly'] is True and st['domainId'] == 42
    code, _, body = get(port, '/hw/api/setup')
    s = json.loads(body)
    assert s['ok'] and [x['markerId'] for x in s['selection']['session']] == [3, 2, 1]
    ws = WS(port)
    hello = ws.recv()
    assert hello['type'] == 'hello' and hello['adapter']['feed'] == 'fixture'
    b = ws.until(lambda m: m['type'] == 'hwbatch' and m['tel']['D1'])
    assert b['source'] == 'fixture'
    hs = ws.until(lambda m: m['type'] == 'hwstatus' and m['markers'])
    assert hs['source'] == 'fixture' and hs['markers'].get('D1') == 3 and hs['dryRun'] is False


def test_everything_but_get_is_refused(fixture_server):
    _, port = fixture_server
    for path in ('/hw/api/state', '/hw/api/setup', '/hw/camera/webcam/status', '/api/start', '/hw/api/flights'):
        for method in ('POST', 'PUT', 'DELETE'):
            assert get(port, path, method)[0] == 405


def test_sim_endpoints_are_not_served_here(fixture_server):
    _, port = fixture_server
    code, _, body = get(port, '/api/state')
    assert code == 404 and b'read-only hardware adapter' in body


def test_missing_ros_gives_a_clear_status(tmp_path):
    ad, srv = start(tmp_path, feed='none')
    try:
        st = json.loads(get(srv.server_address[1], '/hw/api/state')[2])
        assert st['rosAvailable'] is False and '--no-ros' in st['rosReason']
        ws = WS(srv.server_address[1])
        ws.recv()
        hs = ws.until(lambda m: m['type'] == 'hwstatus')
        assert hs['rosAvailable'] is False and hs['ages'] == {} and hs['messages'] == 0
    finally:
        ad.close()
        srv.shutdown()


def test_stale_fixture_ages_grow(tmp_path):
    ad, srv = start(tmp_path, fixture_stop_after=1.0)
    try:
        ws = WS(srv.server_address[1])
        hs = ws.until(lambda m: m['type'] == 'hwstatus' and (m['ages'].get('tel/D1') or 0) > 3, timeout=15)
        assert hs['ages']['tel/D1'] > 3
    finally:
        ad.close()
        srv.shutdown()


def test_video_relays_report_unreachable_services(fixture_server):
    _, port = fixture_server
    for path in ('/hw/camera/webcam/status', '/hw/camera/webcam/overlay.jpg', '/hw/camera/tracker/status'):
        code, ctype, body = get(port, path)
        assert code == 502 and json.loads(body)['unreachable'] is True


def test_video_relays_pass_through_get_only(tmp_path):
    seen = []

    class Cam(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            seen.append(('GET', self.path))
            if self.path == '/status':
                body = json.dumps({'camera': 'ok', 'frames': 12}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/overlay.jpg':
                self.send_response(204)
                self.send_header('Content-Length', '0')
                self.end_headers()
            elif self.path == '/preview/status.json':
                body = b'{"viewers": {"color": 0, "depth": 0}}'
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        def do_POST(self):
            seen.append(('POST', self.path))

    cam = serve(Cam)
    url = f'http://127.0.0.1:{cam.server_address[1]}'
    ad, srv = start(tmp_path, webcam_url=url, tracker_preview_url=url)
    try:
        p = srv.server_address[1]
        assert json.loads(get(p, '/hw/camera/webcam/status')[2])['frames'] == 12
        assert get(p, '/hw/camera/webcam/overlay.jpg')[0] == 204
        assert json.loads(get(p, '/hw/camera/tracker/status')[2])['viewers'] == {'color': 0, 'depth': 0}
        assert all(m == 'GET' for m, _ in seen) and not any('/control' in pth for _, pth in seen)
    finally:
        ad.close()
        srv.shutdown()
        cam.shutdown()


def test_flights_api(tmp_path):
    write_recording(str(tmp_path / 'live_20261205_101500'), with_cmd=True)
    ad, srv = start(tmp_path, feed='none')
    try:
        p = srv.server_address[1]
        lst = json.loads(get(p, '/hw/api/flights')[2])
        assert [f['id'] for f in lst['flights']] == ['live_20261205_101500']
        one = json.loads(get(p, '/hw/api/flights/live_20261205_101500')[2])
        assert one['type'] == 'flight' and one['batch']['cmd']['D1']
        assert get(p, '/hw/api/flights/..%2F..%2Fetc')[0] == 404
        assert get(p, '/hw/api/flights/nope')[0] == 404
    finally:
        ad.close()
        srv.shutdown()
