"""HTTP + WebSocket server of the dashboard adapter (stdlib http.server, like hardware/web_camera.py).

  GET  /api/state   adapter info, launch options (scenarios from scenarios/*.json), process state, current run
  POST /api/start   JSON {formation, drones, waveSeconds, seed, speed, scenario} -> validate, launch
  POST /api/stop    stop the simulation THIS adapter started
  GET  /ws          WebSocket: hello, run, batch (timestamped samples), process, heartbeat
  GET  /*           the built dashboard (dashboard/dist), when present

Binds to 127.0.0.1 by default and only accepts browser requests from the dashboard's own origins, because Start runs
a process on this machine.
"""
from __future__ import annotations

import argparse
import json
import mimetypes
import os
import signal
import queue
import select
import shutil
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

from . import __version__, repo
from .ingest import RunIngest
from .launch_inputs import InputError, build_plan, options
from .process import SimProcess, child_env
from .websocket import OP_CLOSE, OP_PING, OP_PONG, accept_key, encode_frame, read_frame

LIVE_FLIGHT_DOMAIN = 42             # live flights use ROS_DOMAIN_ID=42; tests use 77
DEFAULT_DOMAIN = 88
FLUSH_S, HEARTBEAT_S = 0.05, 1.0
DIST_DIR = os.path.join(os.path.dirname(repo.ADAPTER_DIR), 'dist')


def launch_available() -> tuple[bool, str]:
    if shutil.which('ros2') is None:
        return False, "'ros2' is not on PATH. Run: source /opt/ros/jazzy/setup.bash && source install/setup.bash"
    try:
        from ament_index_python.packages import get_package_prefix
        get_package_prefix('swarm_v4')
    except Exception:  # noqa: BLE001
        return False, ('package swarm_v4 is not built/sourced. Run in the repo: colcon build --symlink-install '
                       '--base-paths src && source install/setup.bash')
    return True, ''


class Client:
    def __init__(self):
        self.q = queue.Queue(maxsize=5000)
        self.dead = False


class Adapter:
    def __init__(self, domain_id: int, localhost_only: bool, test_feed: bool, run_root: str | None,
                 allowed_origins: list):
        self.domain_id = domain_id
        self.localhost_only = localhost_only
        self.run_root = run_root
        self.allowed_origins = set(allowed_origins)
        self.clients, self.clients_lock = set(), threading.Lock()
        self.process = SimProcess(on_change=lambda snap: self.broadcast({'type': 'process', **snap}))
        self.ingest, self.plan = None, None
        self.last_msg_count, self.last_msg_wall = 0, None
        if test_feed:
            from .testfeed import TestFeed
            self.bridge = TestFeed(self.process)
            self.ros_ok, self.ros_reason = True, ''
            self.launch_ok, self.launch_reason = True, ''
        else:
            from .ros_bridge import RosBridge, ros_available
            self.ros_ok, self.ros_reason = ros_available()
            self.launch_ok, self.launch_reason = launch_available()
            self.bridge = RosBridge(domain_id, localhost_only)
            if self.ros_ok:
                err = self.bridge.start()
                if err:
                    self.ros_ok, self.ros_reason = False, err
        self._stop = threading.Event()
        threading.Thread(target=self._pump, name='pump', daemon=True).start()

    # ------------------------------------------------------------------ state
    def info(self):
        return {'version': __version__, 'feed': self.bridge.kind, 'domainId': self.domain_id,
                'localhostOnly': self.localhost_only, 'rosAvailable': self.ros_ok, 'rosReason': self.ros_reason,
                'launchAvailable': self.launch_ok and self.ros_ok,
                'launchReason': self.launch_reason or self.ros_reason, 'repo': os.path.basename(repo.REPO_ROOT)}

    def run_info(self):
        p = self.plan
        if p is None:
            return None
        return {'type': 'run', 'runId': p.run_id, 'config': p.config, 'effective': p.effective,
                'warnings': p.warnings, 'runDir': os.path.relpath(p.run_dir, repo.REPO_ROOT).replace(os.sep, '/'),
                'command': ' '.join(p.argv)}

    def state(self):
        return {'adapter': self.info(), 'options': options(), 'process': self.process.snapshot(),
                'run': self.run_info()}

    # ------------------------------------------------------------------ control
    def start(self, req):
        if not (self.launch_ok and self.ros_ok):
            return 503, {'ok': False, 'errors': [self.launch_reason or self.ros_reason]}
        if self.process.active():
            snap = self.process.snapshot()
            return 409, {'ok': False, 'errors': [f'a simulation is already {snap["state"]} (run {snap["runId"]}); '
                                                 f'press Stop first']}
        try:
            plan = build_plan(req, run_root=self.run_root)
        except InputError as e:
            return 400, {'ok': False, 'errors': e.errors}
        except (FileNotFoundError, ValueError) as e:
            return 400, {'ok': False, 'errors': [str(e)]}
        self.bridge.detach()
        self.plan = plan
        self.ingest = RunIngest(plan.run_id, plan.config['droneIds'], plan.faults)
        self.last_msg_count, self.last_msg_wall = 0, None
        os.makedirs(plan.run_dir, exist_ok=True)
        with open(os.path.join(plan.run_dir, 'dashboard_run.json'), 'w', encoding='utf-8') as fh:
            json.dump({'runId': plan.run_id, 'argv': plan.argv, 'config': plan.config, 'effective': plan.effective,
                       'domainId': self.domain_id, 'feed': self.bridge.kind}, fh, indent=2)
        self.broadcast(self.run_info())                 # browsers clear the previous run on this message
        if self.bridge.kind == 'test':
            argv = self.bridge.launch_argv(plan)
            self.bridge.attach(self.ingest, plan)
        else:
            argv = plan.argv
            self.bridge.attach(self.ingest)
        self.process.start(plan.run_id, argv, child_env(self.domain_id, self.localhost_only), repo.REPO_ROOT,
                           os.path.join(plan.run_dir, 'console.log'))
        return 200, {'ok': True, 'run': self.run_info(), 'process': self.process.snapshot(), 'warnings': plan.warnings}

    def stop(self):
        if not self.process.stop():
            return 409, {'ok': False, 'errors': ['no simulation started by this dashboard is running']}
        return 200, {'ok': True, 'process': self.process.snapshot()}

    # ------------------------------------------------------------------ streaming
    def broadcast(self, msg):
        if msg is None:
            return
        data = json.dumps(msg, separators=(',', ':'), allow_nan=False, default=str)
        with self.clients_lock:
            for c in list(self.clients):
                try:
                    c.q.put_nowait(data)
                except queue.Full:
                    c.dead = True             # too slow: drop; the browser reconnects and gets a full replay

    def _pump(self):
        next_hb = 0.0
        while not self._stop.is_set():
            time.sleep(FLUSH_S)
            ing = self.ingest
            if ing is not None:
                b = ing.take_batch()
                if b is not None:
                    self.broadcast(b)
                if ing.messages != self.last_msg_count:
                    self.last_msg_count, self.last_msg_wall = ing.messages, time.time()
                    if self.process.run_id == ing.run_id:
                        self.process.note_ros_activity()
                end = ing.mission_outcome()
                if end and self.process.run_id == ing.run_id:
                    self.process.note_mission_end(*end)
            now = time.time()
            if now >= next_hb:
                next_hb = now + HEARTBEAT_S
                self.broadcast({'type': 'heartbeat', 'wall': now, 'clock': ing.clock if ing else None,
                                'runId': ing.run_id if ing else None,
                                'rosAgeS': None if self.last_msg_wall is None else round(now - self.last_msg_wall, 2),
                                'bridgeAlive': self.bridge.alive(), 'processState': self.process.state})

    def register(self, client):
        with self.clients_lock:
            self.clients.add(client)
        hello = {'type': 'hello', **self.state()}
        client.q.put(json.dumps(hello, default=str))
        run = self.run_info()
        if run:
            client.q.put(json.dumps(run, default=str))
            if self.ingest is not None:
                client.q.put(json.dumps(self.ingest.full_batch(), allow_nan=False, default=str))

    def unregister(self, client):
        with self.clients_lock:
            self.clients.discard(client)

    def close(self):
        """Adapter shutdown: stop the simulation this adapter started and wait until it has exited."""
        self._stop.set()
        if self.process.stop(wait=True):
            print('stopped the simulation started by this adapter', flush=True)
        self.bridge.close()


def make_handler(adapter: Adapter):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'PlutoDashboardAdapter/' + __version__

        def log_message(self, fmt, *args):  # quiet
            pass

        def _origin_ok(self):
            origin = self.headers.get('Origin')
            if origin is None:
                return True                    # curl / same-origin GET
            host = self.headers.get('Host', '')
            return origin in adapter.allowed_origins or urlsplit(origin).netloc == host

        def _json(self, code, body):
            data = json.dumps(body, default=str).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == '/api/state':
                return self._json(200, adapter.state())
            if path == '/ws':
                if not self._origin_ok():
                    return self._json(403, {'ok': False, 'errors': ['origin not allowed']})
                return self._websocket()
            return self._static(path)

        def do_POST(self):
            path = urlsplit(self.path).path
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
            if path == '/api/start':
                return self._json(*adapter.start(body if isinstance(body, dict) else {}))
            if path == '/api/stop':
                return self._json(*adapter.stop())
            return self._json(404, {'ok': False, 'errors': ['not found']})

        def _static(self, path):
            if not os.path.isdir(DIST_DIR):
                return self._json(404, {'ok': False, 'errors': ['dashboard not built: run npm run build in dashboard/']})
            rel = os.path.normpath(path.lstrip('/')) if path not in ('', '/') else 'index.html'
            full = os.path.join(DIST_DIR, rel)
            if not os.path.abspath(full).startswith(os.path.abspath(DIST_DIR)) or not os.path.isfile(full):
                full = os.path.join(DIST_DIR, 'index.html')
            with open(full, 'rb') as fh:
                data = fh.read()
            self.send_response(200)
            self.send_header('Content-Type', mimetypes.guess_type(full)[0] or 'application/octet-stream')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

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
            adapter.register(client)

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
                        data = client.q.get(timeout=0.25)
                        sock.sendall(encode_frame(data.encode()))
                    except queue.Empty:
                        pass
                    r, _, _ = select.select([sock], [], [], 0)
                    if r:
                        op, payload = read_frame(recv_exact)
                        if op == OP_CLOSE:
                            sock.sendall(encode_frame(b'', OP_CLOSE))
                            break
                        if op == OP_PING:
                            sock.sendall(encode_frame(payload, OP_PONG))
            except (ConnectionError, OSError, ValueError):
                pass
            finally:
                adapter.unregister(client)

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description='Pluto Swarm dashboard adapter: simulator launch + ROS 2 -> WebSocket')
    ap.add_argument('--host', default='127.0.0.1', help='bind address (default 127.0.0.1: this machine only)')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--domain', type=int, default=int(os.environ.get('DASHBOARD_SIM_DOMAIN', DEFAULT_DOMAIN)),
                    help=f'ROS_DOMAIN_ID of the dashboard simulation (default {DEFAULT_DOMAIN}; {LIVE_FLIGHT_DOMAIN} = '
                         f'live flights is refused)')
    ap.add_argument('--network-discovery', action='store_true',
                    help='let DDS discovery leave this machine (default: ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)')
    ap.add_argument('--test-feed', action='store_true',
                    help='no ROS: synthetic feed + stand-in launch process, for UI checks only (labelled in the UI)')
    ap.add_argument('--run-root', default=None, help='run folders (default <repo>/sim_logs)')
    ap.add_argument('--allow-origin', action='append', default=[],
                    help='extra browser origin allowed to call the API (default: the dashboard dev server)')
    a = ap.parse_args(argv)
    if a.domain == LIVE_FLIGHT_DOMAIN:
        ap.error(f'ROS_DOMAIN_ID {LIVE_FLIGHT_DOMAIN} is the live-flight domain; pick another --domain')
    if not 0 <= a.domain <= 101:
        ap.error('--domain must be 0..101')
    origins = ['http://127.0.0.1:5173', 'http://localhost:5173', f'http://127.0.0.1:{a.port}',
               f'http://localhost:{a.port}', *a.allow_origin]
    adapter = Adapter(a.domain, not a.network_discovery, a.test_feed, a.run_root, origins)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(adapter))
    srv.daemon_threads = True
    info = adapter.info()
    print(f'dashboard adapter {__version__} on http://{a.host}:{a.port}  feed={info["feed"]}  '
          f'sim ROS_DOMAIN_ID={a.domain}{" (localhost discovery)" if adapter.localhost_only else ""}', flush=True)
    if not info['launchAvailable']:
        print(f'  Start is disabled: {info["launchReason"]}', flush=True)
    def _shutdown_signal(signum, _frame):
        raise KeyboardInterrupt(f'signal {signum}')

    for name in ('SIGTERM', 'SIGHUP'):                      # closing the terminal / kill: same cleanup as Ctrl-C
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), _shutdown_signal)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        adapter.close()
        srv.server_close()


if __name__ == '__main__':
    main()
