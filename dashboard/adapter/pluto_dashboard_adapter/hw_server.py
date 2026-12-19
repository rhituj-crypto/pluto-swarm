"""READ-ONLY hardware adapter (Steps 3 and 4): its own process, its own port (8766), its own ROS domain connection.

  GET /hw/api/state                    adapter info (feed, domain, ROS available), camera endpoints, log folder
  GET /hw/api/setup                    Mission Setup: mission.yaml + hardware.yaml through the repo loaders
  GET /hw/ws                           WebSocket: hello, hwbatch (samples), hwstatus (1 Hz: topic ages, status)
  GET /hw/camera/webcam/status         relay of the webcam service (hardware/web_camera.py, :8080) /status
  GET /hw/camera/webcam/overlay.jpg    relay of its /overlay.jpg (newest detection overlay; 204 = none yet)
  GET /hw/camera/tracker/status        relay of the D455f tracker preview /preview/status.json (--preview-port)
  GET /hw/api/flights                  Previous Flights: run folders of --log-dir
  GET /hw/api/flights/<run>            one run, ready to replay
  GET /hw/api/calibration?drone=D3[&flights=a,b][&last=10]
                                       calibration preview of one PHYSICAL drone (tools/fit_hover_throttle.py fit,
                                       hardware.yaml diff for manual review; nothing is written)
  GET /hw/api/health                   Fleet Health: each drone against its own flight history
  GET /*                               the built dashboard (dashboard/dist)

With --control (./dashboard.sh) it ALSO loads hw_control.py (tag hwrun): GET /hw/api/run and POST /hw/api/run/launch,
/stop, /land, /kill (the operator's Run panel in Live Demo). Without --control:
Every other method is refused (405). It never launches or stops a process, never publishes on a ROS topic, never sets
a ROS parameter and never writes a file. The webcam's token-gated POST /control (land / kill) is not relayed.
"""
from __future__ import annotations

import argparse
import json
import mimetypes
import os
import queue
import select
import signal
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlsplit

from . import __version__, fleet, flights, hw_setup, repo
from .hw_ingest import HwIngest
from .websocket import OP_CLOSE, OP_PING, OP_PONG, accept_key, encode_frame, read_frame

DIST_DIR = os.path.join(os.path.dirname(repo.ADAPTER_DIR), 'dist')
FLUSH_S, HEARTBEAT_S = 0.1, 1.0
RELAY_TIMEOUT_S = 1.5


class Client:
    def __init__(self):
        self.q = queue.Queue(maxsize=2000)
        self.dead = False


class HwAdapter:
    def __init__(self, *, domain_id, feed, launch_args, log_dir, webcam_url, tracker_preview_url, origins,
                 fixture_kwargs=None, fixture_stop_after=None, control=False):
        self.domain_id, self.launch_args, self.log_dir = domain_id, launch_args, log_dir
        self.webcam_url, self.tracker_preview_url = webcam_url.rstrip('/'), tracker_preview_url.rstrip('/')
        self.allowed_origins = set(origins)
        self.clients, self.clients_lock = set(), threading.Lock()
        self.ingest = HwIngest(source='fixture' if feed == 'fixture' else 'ros')
        self.ros_ok, self.ros_reason = True, ''
        if feed == 'fixture':
            from .hw_fixture import FixtureFeed
            self.bridge = FixtureFeed(self.ingest, fixture_kwargs, stop_after_s=fixture_stop_after)
            self.bridge.start()
        elif feed == 'none':
            self.bridge, self.ros_ok, self.ros_reason = None, False, 'started with --no-ros (logs and setup only)'
        else:
            from .hw_ros_bridge import HwRosBridge, ros_available
            self.ros_ok, self.ros_reason = ros_available()
            self.bridge = HwRosBridge(domain_id, self.ingest)
            if self.ros_ok:
                err = self.bridge.start()
                if err:
                    self.ros_ok, self.ros_reason = False, err
        self.feed = feed
        self.control = None
        if control:                                   # tag hwrun: Run panel (only with --control)
            from .hw_control import HwControl
            self.control = HwControl(domain_id, self.ingest,
                                     on_change=lambda snap: self.broadcast({'type': 'hwprocess', **snap}))
        self._stop = threading.Event()
        threading.Thread(target=self._pump, name='hw-pump', daemon=True).start()

    def info(self):
        return {'version': __version__, 'feed': self.feed, 'domainId': self.domain_id,
                'readOnly': self.control is None, 'control': self.control is not None,
                'rosAvailable': self.ros_ok, 'rosReason': self.ros_reason,
                'bridgeAlive': bool(self.bridge and self.bridge.alive()),
                'camera': {'webcamRelay': '/hw/camera/webcam', 'webcamUrl': self.webcam_url,
                           'trackerPreviewUrl': self.tracker_preview_url,
                           'trackerStatusRelay': '/hw/camera/tracker/status'},
                'logDir': self.log_dir, 'launchArgs': self.launch_args or None}

    def setup(self):
        try:
            return 200, {'ok': True, **hw_setup.mission_setup(self.launch_args)}
        except hw_setup.SetupError as e:
            return 200, {'ok': False, 'error': str(e)}

    # ------------------------------------------------------------------ streaming
    def broadcast(self, msg):
        data = json.dumps(msg, separators=(',', ':'), allow_nan=False, default=str)
        with self.clients_lock:
            for c in list(self.clients):
                try:
                    c.q.put_nowait(data)
                except queue.Full:
                    c.dead = True

    def _pump(self):
        next_hb = 0.0
        while not self._stop.is_set():
            time.sleep(FLUSH_S)
            b = self.ingest.take_batch()
            if b is not None:
                self.broadcast(b)
            now = time.time()
            if now >= next_hb:
                next_hb = now + HEARTBEAT_S
                snap = self.ingest.snapshot()
                snap.update(rosAvailable=self.ros_ok, rosReason=self.ros_reason,
                            bridgeAlive=bool(self.bridge and self.bridge.alive()))
                self.broadcast(snap)

    def register(self, client):
        with self.clients_lock:
            self.clients.add(client)
        client.q.put(json.dumps({'type': 'hello', 'adapter': self.info()}, default=str))
        client.q.put(json.dumps(self.ingest.full_batch(), allow_nan=False, default=str))

    def unregister(self, client):
        with self.clients_lock:
            self.clients.discard(client)

    def known_markers(self):
        code, body = self.setup()
        return [d['markerId'] for d in (body.get('drones') or [])] if body.get('ok') else []

    def close(self):
        self._stop.set()
        if self.control is not None:
            self.control.close()
        if self.bridge is not None:
            self.bridge.close()

    # ------------------------------------------------------------------ camera relays (GET only)
    def relay(self, url):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, method='GET'), timeout=RELAY_TIMEOUT_S) as r:
                return r.status, r.headers.get('Content-Type') or 'application/octet-stream', r.read(4 * 1024 * 1024)
        except urllib.error.HTTPError as e:
            return e.code, 'application/json', json.dumps({'ok': False, 'error': f'{url}: HTTP {e.code}'}).encode()
        except (urllib.error.URLError, OSError, ValueError) as e:
            reason = getattr(e, 'reason', e)
            return 502, 'application/json', json.dumps(
                {'ok': False, 'unreachable': True, 'error': f'not reachable: {url} ({reason})'}).encode()


def make_handler(ad: HwAdapter):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'PlutoDashboardHwAdapter/' + __version__

        def log_message(self, fmt, *args):
            pass

        def _origin_ok(self):
            origin = self.headers.get('Origin')
            if origin is None:
                return True
            return origin in ad.allowed_origins or urlsplit(origin).netloc == self.headers.get('Host', '')

        def _send(self, code, ctype, data: bytes):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            if data:
                self.wfile.write(data)

        def _json(self, code, body):
            self._send(code, 'application/json', json.dumps(body, default=str, allow_nan=False).encode())

        def _refuse(self):
            n = min(int(self.headers.get('Content-Length') or 0), 64 * 1024)
            if n:
                self.rfile.read(n)                     # drain (ignored), so the reply reaches the client
            self.close_connection = True
            self.send_response(405)
            self.send_header('Allow', 'GET')
            self.send_header('Content-Type', 'application/json')
            body = b'{"ok":false,"errors":["read-only: this adapter answers GET only"]}'
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        do_PUT = do_DELETE = do_PATCH = _refuse

        def do_POST(self):
            path = urlsplit(self.path).path
            if ad.control is None or not path.startswith('/hw/api/run/'):
                return self._refuse()
            if not self._origin_ok():
                return self._json(403, {'ok': False, 'errors': ['origin not allowed']})
            if 'application/json' not in (self.headers.get('Content-Type') or ''):
                return self._json(415, {'ok': False, 'errors': ['send JSON (Content-Type: application/json)']})
            n = int(self.headers.get('Content-Length') or 0)
            if n > 64 * 1024:
                return self._json(413, {'ok': False, 'errors': ['request too large']})
            try:
                body = json.loads(self.rfile.read(n) or b'{}')
            except ValueError:
                return self._json(400, {'ok': False, 'errors': ['invalid JSON']})
            act = path[len('/hw/api/run/'):]
            if act == 'launch':
                return self._json(*ad.control.launch(body, ad.known_markers()))
            if act == 'stop':
                return self._json(*ad.control.stop(body))
            if act == 'land':
                return self._json(*ad.control.land())
            if act == 'kill':
                return self._json(*ad.control.kill())
            return self._json(404, {'ok': False, 'errors': ['not found']})

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/hw/api/state':
                return self._json(200, ad.info())
            if path == '/hw/api/run':
                if ad.control is None:
                    return self._json(404, {'ok': False, 'errors': ['run control off: start with ./dashboard.sh '
                                                                     '(run_hw_adapter.py --control)']})
                return self._json(200, ad.control.state())
            if path == '/hw/api/setup':
                return self._json(*ad.setup())
            if path == '/hw/api/flights':
                return self._json(200, flights.list_flights(ad.log_dir))
            if path.startswith('/hw/api/flights/'):
                try:
                    return self._json(200, flights.load_flight(ad.log_dir, unquote(path[len('/hw/api/flights/'):])))
                except flights.FlightError as e:
                    return self._json(404, {'ok': False, 'errors': [str(e)]})
            if path == '/hw/api/calibration':
                q = parse_qs(urlsplit(self.path).query)
                try:
                    last = int((q.get('last') or ['10'])[0])
                    if not 1 <= last <= 50:
                        raise ValueError
                except ValueError:
                    return self._json(400, {'ok': False, 'errors': ['last must be 1..50']})
                try:
                    return self._json(200, fleet.calibration_json(ad.log_dir, (q.get('drone') or [''])[0],
                                                                  (q.get('flights') or [None])[0], last))
                except fleet.FleetError as e:
                    return self._json(404, {'ok': False, 'errors': [str(e)]})
            if path == '/hw/api/health':
                return self._json(200, fleet.fleet_health(ad.log_dir))
            if path == '/hw/camera/webcam/status':
                return self._send(*self._relay(ad.webcam_url + '/status'))
            if path == '/hw/camera/webcam/overlay.jpg':
                return self._send(*self._relay(ad.webcam_url + '/overlay.jpg'))
            if path == '/hw/camera/tracker/status':
                return self._send(*self._relay(ad.tracker_preview_url + '/preview/status.json'))
            if path == '/hw/ws':
                if not self._origin_ok():
                    return self._json(403, {'ok': False, 'errors': ['origin not allowed']})
                return self._websocket()
            if path.startswith('/api/') or path.startswith('/ws'):
                return self._json(404, {'ok': False, 'errors': ['this is the read-only hardware adapter; the '
                                                                'simulation adapter is run_adapter.py']})
            return self._static(path)

        def _relay(self, url):
            code, ctype, data = ad.relay(url)
            return code, ctype, data

        def _static(self, path):
            if not os.path.isdir(DIST_DIR):
                return self._json(404, {'ok': False, 'errors': ['dashboard not built: run npm run build in dashboard/']})
            rel = os.path.normpath(path.lstrip('/')) if path not in ('', '/') else 'index.html'
            full = os.path.join(DIST_DIR, rel)
            if not os.path.abspath(full).startswith(os.path.abspath(DIST_DIR)) or not os.path.isfile(full):
                full = os.path.join(DIST_DIR, 'index.html')
            with open(full, 'rb') as fh:
                data = fh.read()
            self._send(200, mimetypes.guess_type(full)[0] or 'application/octet-stream', data)

        def _websocket(self):
            key = self.headers.get('Sec-WebSocket-Key')
            if not key or 'websocket' not in (self.headers.get('Upgrade') or '').lower():
                return self._json(400, {'ok': False, 'errors': ['expected a WebSocket upgrade']})
            self.send_response(101, 'Switching Protocols')
            self.send_header('Upgrade', 'websocket')
            self.send_header('Connection', 'Upgrade')
            self.send_header('Sec-WebSocket-Accept', accept_key(key))
            self.end_headers()
            self.close_connection = True
            sock = self.connection
            client = Client()
            ad.register(client)

            def recv_exact(n):
                buf = b''
                while len(buf) < n:
                    chunk = sock.recv(n - len(buf))
                    if not chunk:
                        raise ConnectionError('closed')
                    buf += chunk
                return buf

            try:
                while not client.dead:
                    try:
                        sock.sendall(encode_frame(client.q.get(timeout=0.25).encode()))
                    except queue.Empty:
                        pass
                    r, _, _ = select.select([sock], [], [], 0)
                    if r:
                        op, payload = read_frame(recv_exact)
                        if op == OP_CLOSE:
                            sock.sendall(encode_frame(b'', OP_CLOSE))
                            break
                        if op == OP_PING:
                            sock.sendall(encode_frame(payload, OP_PONG))   # anything else from the browser is ignored
            except (ConnectionError, OSError, ValueError):
                pass
            finally:
                ad.unregister(client)

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description='Pluto Swarm dashboard: READ-ONLY hardware viewer and flight-log replay')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8766)
    ap.add_argument('--domain', type=int, default=int(os.environ.get('ROS_DOMAIN_ID') or 42),
                    help='ROS_DOMAIN_ID of the hardware stack to watch (default: $ROS_DOMAIN_ID, else 42)')
    ap.add_argument('--launch-args', default=os.environ.get('DASHBOARD_HW_LAUNCH_ARGS', ''),
                    help='the arguments the hardware launch was started with, e.g. "task:=circle drones:=m3,m2" '
                         '(Mission Setup shows them as overrides; nothing is launched)')
    ap.add_argument('--log-dir', default=os.environ.get('DASHBOARD_LOG_DIR', flights.DEFAULT_LOG_DIR),
                    help='run folders for Previous Flights (default ~/swarm_hw_logs)')
    ap.add_argument('--webcam-url', default='http://127.0.0.1:8080', help='webcam service of vision:=browser')
    ap.add_argument('--tracker-preview-url', default='http://127.0.0.1:8092',
                    help='D455f tracker preview (tracker started with --preview-port 8092)')
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--fixture', action='store_true', help='TEST DATA: synthetic hardware-shaped feed, no ROS')
    g.add_argument('--no-ros', action='store_true', help='no live connection: Mission Setup and Previous Flights only')
    ap.add_argument('--fixture-dry-run', action='store_true')
    ap.add_argument('--fixture-markers', default='3,2,1', help='marker of run D1, D2, ... (default 3,2,1)')
    ap.add_argument('--fixture-task', default='line', choices=['line', 'circle'])
    ap.add_argument('--fixture-reject', default=None, help='e.g. PREFLIGHT_START_SPACING: preflight rejected')
    ap.add_argument('--fixture-stop-after', type=float, default=None, help='fixture goes silent after S s (stale)')
    ap.add_argument('--allow-origin', action='append', default=[])
    ap.add_argument('--control', action='store_true',
                    help='enable the Live Demo Run panel: start/stop the hardware launch, LAND, KILL (tag hwrun)')
    a = ap.parse_args(argv)
    if not 0 <= a.domain <= 232:
        ap.error('--domain must be 0..232')
    origins = ['http://127.0.0.1:5173', 'http://localhost:5173', f'http://127.0.0.1:{a.port}',
               f'http://localhost:{a.port}', *a.allow_origin]
    feed = 'fixture' if a.fixture else 'none' if a.no_ros else 'ros'
    fk = {'markers': [int(m) for m in a.fixture_markers.split(',') if m.strip()], 'task': a.fixture_task,
          'dry_run': a.fixture_dry_run, 'reject': a.fixture_reject}
    ad = HwAdapter(domain_id=a.domain, feed=feed, launch_args=a.launch_args, log_dir=os.path.expanduser(a.log_dir),
                   webcam_url=a.webcam_url, tracker_preview_url=a.tracker_preview_url, origins=origins,
                   fixture_kwargs=fk, fixture_stop_after=a.fixture_stop_after,
                   control=a.control and feed == 'ros')
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(ad))
    srv.daemon_threads = True
    mode = 'RUN CONTROL (launch / land / kill)' if ad.control else 'READ-ONLY'
    print(f'hardware viewer ({mode}) {__version__} on http://{a.host}:{a.port}  feed={feed}  '
          f'ROS_DOMAIN_ID={a.domain}  logs={ad.log_dir}', flush=True)
    if not ad.ros_ok:
        print(f'  live hardware data unavailable: {ad.ros_reason}', flush=True)

    def _sig(signum, _frame):
        raise KeyboardInterrupt(f'signal {signum}')

    for name in ('SIGTERM', 'SIGHUP'):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), _sig)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ad.close()
        srv.server_close()


if __name__ == '__main__':
    main()
