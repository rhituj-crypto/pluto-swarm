"""Opt-in D455f tracker preview (d455f_aruco/d455f_aruco_ros2/preview_stream.py), with FAKE frames: no camera.

Checks: no viewer = no work; a viewer gets the newest frame only; closing a viewer leaves the producer (stand-in for
the tracker loops) running at the same rate; depth colour map; headless outlines; GET only.
"""
import http.client
import os
import socket
import sys
import threading
import time
import types

import pytest

cv2 = pytest.importorskip('cv2')
np = pytest.importorskip('numpy')

TRACKER = os.path.join(os.path.dirname(__file__), '..', '..', 'd455f_aruco', 'd455f_aruco_ros2')
if not os.path.isdir(TRACKER):
    pytest.skip('d455f_aruco tracker folder not in this checkout', allow_module_level=True)
sys.path.insert(0, os.path.abspath(TRACKER))
import preview_stream as ps  # noqa: E402


class Latest:                      # same contract as d455f_aruco_swarm.Latest, plus a read counter
    def __init__(self):
        self.lock = threading.Lock()
        self.value, self.version, self.reads = None, 0, 0

    def put(self, value):
        with self.lock:
            self.value, self.version = value, self.version + 1

    def get(self):
        with self.lock:
            self.reads += 1
            return self.version, self.value


class Frame:
    def __init__(self, arr):
        self.arr = arr

    def get_data(self):
        return self.arr

    def __bool__(self):
        return True


class FrameSet:
    def __init__(self, color, depth):
        self.c, self.d = Frame(color), Frame(depth)

    def get_color_frame(self):
        return self.c

    def get_depth_frame(self):
        return self.d


def packet(i):
    color = np.full((360, 640, 3), i % 255, np.uint8)
    depth = np.full((240, 424), 1500, np.uint16)
    depth[:20] = 0
    return (time.monotonic(), time.time(), FrameSet(color, depth), (1, 60, None, None, None, None, 0.001))


class Producer:
    """Stand-in for the tracker's capture + process threads: puts a packet and an event every 1/hz s."""

    def __init__(self, incoming, outgoing, hz=60.0, display=False):
        self.incoming, self.outgoing, self.hz, self.display = incoming, outgoing, hz, display
        self.count, self.stop = 0, threading.Event()
        self.t = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            pk = packet(self.count)
            self.incoming.put(pk)
            event = {'capture_monotonic_s': pk[0], 'drones': [
                {'id': 2, 'status': 'TRACKED', 'verified': True,
                 'corners_px': [[100, 100], [140, 100], [140, 140], [100, 140]]}]}
            img = np.zeros((360, 640, 3), np.uint8) if self.display else None
            self.outgoing.put((img, event))
            self.count += 1
            self.stop.wait(1.0 / self.hz)

    def rate(self, seconds):
        c0 = self.count
        time.sleep(seconds)
        return (self.count - c0) / seconds


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


@pytest.fixture
def rig():
    inc, out, st = Latest(), Latest(), Latest()
    st.put('LIVE 1280x720@60 | depth 848x480')
    prod = Producer(inc, out)
    prod.t.start()
    pv = ps.PreviewStream(inc, out, st, port=free_port(), fps=20).start()
    yield types.SimpleNamespace(inc=inc, out=out, st=st, prod=prod, pv=pv)
    pv.close()
    prod.stop.set()


def get(pv, path):
    c = http.client.HTTPConnection('127.0.0.1', pv.port, timeout=5)
    c.request('GET', path)
    r = c.getresponse()
    return r.status, r.getheader('Content-Type'), r.read(), r


def test_no_viewer_means_no_reads_and_no_encoding(rig):
    time.sleep(0.6)
    assert rig.pv.encoded == {'color': 0, 'depth': 0}
    # the encoder never touched the mailboxes: only the producer wrote; no get() from the preview
    assert rig.inc.reads == 0 and rig.out.reads == 0


def test_status_is_read_only_json_with_cors(rig):
    code, ctype, body, r = get(rig.pv, '/preview/status.json')
    assert code == 200 and ctype == 'application/json' and r.getheader('Access-Control-Allow-Origin') == '*'
    import json
    s = json.loads(body)
    assert s['readOnly'] is True and s['viewers'] == {'color': 0, 'depth': 0}
    assert s['cameraHealth'].startswith('LIVE')
    c = http.client.HTTPConnection('127.0.0.1', rig.pv.port, timeout=5)
    c.request('POST', '/preview/status.json', body=b'{}')
    assert c.getresponse().status == 405


def test_single_jpegs_colour_and_depth(rig):
    code, ctype, body, _ = get(rig.pv, '/preview/color.jpg')
    assert code == 200 and ctype == 'image/jpeg' and body[:2] == b'\xff\xd8'
    img = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[1] == 640
    code, _, body, _ = get(rig.pv, '/preview/depth.jpg')
    assert code == 200 and body[:2] == b'\xff\xd8'
    s = rig.pv.snapshot()
    assert s['depthAvailable'] is True and s['annotated'] is False and s['viewers'] == {'color': 0, 'depth': 0}


def read_parts(sock, n, delay=0.0):
    """Read n MJPEG parts from a raw socket; return their sizes."""
    f = sock.makefile('rb')
    while f.readline() not in (b'\r\n', b''):         # response headers
        pass
    sizes = []
    while len(sizes) < n:
        line = f.readline()
        if line.startswith(b'Content-Length:'):
            size = int(line.split(b':')[1])
            f.readline()
            f.read(size)
            f.readline()
            sizes.append(size)
            time.sleep(delay)
    return sizes


def open_stream(pv, kind):
    s = socket.create_connection(('127.0.0.1', pv.port), timeout=5)
    s.sendall(f'GET /preview/{kind}.mjpg HTTP/1.1\r\nHost: x\r\n\r\n'.encode())
    return s


def test_mjpeg_viewer_then_close_leaves_producer_running(rig):
    base = rig.prod.rate(1.0)
    s = open_stream(rig.pv, 'color')
    assert len(read_parts(s, 5)) == 5
    assert rig.pv.snapshot()['viewers']['color'] == 1
    during = rig.prod.rate(1.0)
    s.close()                                            # the browser goes away
    deadline = time.time() + 5
    while rig.pv.snapshot()['viewers']['color'] and time.time() < deadline:
        time.sleep(0.05)
    assert rig.pv.snapshot()['viewers']['color'] == 0
    after = rig.prod.rate(1.0)
    assert rig.prod.t.is_alive()
    # the "tracker" rate is not changed by opening / closing the preview (generous bound: Windows timer jitter)
    assert during > 0.7 * base and after > 0.7 * base, (base, during, after)
    encoded = dict(rig.pv.encoded)
    time.sleep(0.6)
    assert rig.pv.encoded == encoded, 'encoding stops when the last viewer leaves'


def test_slow_viewer_gets_newest_frames_only(rig):
    s = open_stream(rig.pv, 'color')
    read_parts(s, 1)
    seq_before = rig.pv.frames['color'][0]
    read_parts(s, 2, delay=0.5)                          # a viewer that takes 0.5 s per frame
    seq_after = rig.pv.frames['color'][0]
    s.close()
    # the encoder kept going (20 fps) while the viewer read only 2 frames: it skipped, nothing queued up
    assert seq_after - seq_before >= 10


def test_two_viewers_one_closes(rig):
    a, b = open_stream(rig.pv, 'color'), open_stream(rig.pv, 'depth')
    read_parts(a, 2)
    read_parts(b, 2)
    a.close()
    assert len(read_parts(b, 3)) == 3                    # the other viewer keeps streaming
    b.close()


def test_depth_colormap_black_where_no_depth():
    raw = np.array([[0, 300, 4000]], np.uint16)
    img = ps.depth_colormap(raw, 0.001)
    assert img[0, 0].tolist() == [0, 0, 0]
    assert img[0, 1].tolist() != img[0, 2].tolist()


def test_annotated_display_is_used_when_the_tracker_draws():
    inc, out, st = Latest(), Latest(), Latest()
    st.put('LIVE')
    prod = Producer(inc, out, display=True)
    prod.t.start()
    pv = ps.PreviewStream(inc, out, st, port=free_port())
    try:
        time.sleep(0.1)
        pv.encode_once(['color'])
        assert pv.annotated is True and pv.frames['color'][1] is not None
    finally:
        prod.stop.set()


def test_preview_problem_never_raises_into_the_tracker():
    # an address that cannot be bound (the same path as a port in use): preview disabled, no exception
    args = types.SimpleNamespace(preview_port=free_port(), preview_host='256.0.0.1', preview_fps=10.,
                                 preview_width=640)
    assert ps.start_from_args(args, Latest(), Latest(), Latest()) is None
    assert ps.start_from_args(types.SimpleNamespace(preview_port=0), None, None, None) is None


def test_encoder_error_stops_only_the_preview():
    class Broken(Latest):
        def get(self):
            raise RuntimeError('frame pool exhausted')
    st = Latest()
    st.put('LIVE')
    pv = ps.PreviewStream(Broken(), Latest(), st, port=free_port()).start()
    try:
        pv.add_viewer('color')
        deadline = time.time() + 3
        while pv.error is None and time.time() < deadline:
            time.sleep(0.05)
        assert 'frame pool exhausted' in pv.error
        assert pv.snapshot()['ok'] is False
    finally:
        pv.close()


def test_tracker_flags_default_off_and_opt_in(monkeypatch):
    """parse_args of the tracker (pyrealsense2 stubbed: only the argument parser is used)."""
    monkeypatch.setitem(sys.modules, 'pyrealsense2', types.ModuleType('pyrealsense2'))
    try:
        import d455f_aruco_swarm as tracker
    except ImportError as exc:                                   # other tracker dependencies missing here
        pytest.skip(f'tracker module not importable: {exc}')
    a = tracker.parse_args(['--output-mode', 'raw', '--headless'])
    assert a.preview_port == 0 and a.preview_host == '127.0.0.1'          # default: no preview at all
    a = tracker.parse_args(['--output-mode', 'raw', '--headless', '--preview-port', '8092'])
    assert a.preview_port == 8092
    with pytest.raises(SystemExit):
        tracker.parse_args(['--output-mode', 'raw', '--preview-port', '70000'])
