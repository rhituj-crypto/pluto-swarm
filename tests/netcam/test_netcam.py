"""Network camera pipeline (tag netcam): streamer wire format + codecs, the tracker's network source (software device
frames with the streamer's calibration), and a socket round trip of the real send loop. No camera, no ROS."""
import os
import socket
import sys
import threading
import time
import types

import pytest

np = pytest.importorskip('numpy')
rs = pytest.importorskip('pyrealsense2')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TRACKER = os.path.join(REPO, 'd455f_aruco', 'd455f_aruco_ros2')
sys.path.insert(0, os.path.join(REPO, 'tools'))
if not os.path.isfile(os.path.join(TRACKER, 'network_source.py')):
    pytest.skip('camera tracker (d455f_aruco) not in this checkout', allow_module_level=True)
sys.path.insert(0, TRACKER)

import d455_stream_server as srv  # noqa: E402
import network_source as ns  # noqa: E402

W, H = 64, 48
INTR = {'width': W, 'height': H, 'fx': 50.0, 'fy': 50.0, 'ppx': 32.0, 'ppy': 24.0, 'model': 2, 'coeffs': [0.0] * 5}
META = {'type': 'meta', 'generation': 1, 'fps': 30, 'depth_intrinsics': INTR, 'color_intrinsics': dict(INTR),
        'depth_to_color': {'rotation': [1, 0, 0, 0, 1, 0, 0, 0, 1], 'translation': [0.059, 0, 0]},
        'color_to_depth': {'rotation': [1, 0, 0, 0, 1, 0, 0, 0, 1], 'translation': [-0.059, 0, 0]},
        'depth_scale': 0.001, 'device': 'TEST', 'serial': '0', 'firmware': '0'}


def images(n=1):
    rng = np.random.default_rng(n)
    color = rng.integers(0, 255, (H, W, 3), dtype=np.uint8)
    depth = rng.integers(0, 65535, (H, W), dtype=np.uint16)
    return color, depth


def frame_header(n, codec_c, codec_d, c, d):
    now = time.time()
    return {'type': 'frame', 'generation': 1, 'unix_s': now, 'color_frame': n, 'depth_frame': n,
            'color_ts_ms': now * 1000, 'depth_ts_ms': now * 1000, 'color_domain': 1, 'depth_domain': 1,
            'color_shape': [H, W, 3], 'depth_shape': [H, W], 'color_codec': codec_c, 'depth_codec': codec_d,
            'color_len': len(c), 'depth_len': len(d)}


@pytest.mark.parametrize('cc', ['raw', 'png'])
@pytest.mark.parametrize('dc', ['raw', 'zlib', 'png'])
def test_lossless_codecs_round_trip(cc, dc):
    if (cc == 'png' or dc == 'png') and srv.cv2 is None:
        pytest.skip('opencv missing')
    color, depth = images()
    c, d = srv.encode_color(color, cc), srv.encode_depth(depth, dc)
    hdr = frame_header(1, cc, dc, c, d)
    assert np.array_equal(ns.decode_color(hdr, c), color)
    assert np.array_equal(ns.decode_depth(hdr, d), depth)          # every 16-bit level survives


def test_parse_source():
    assert ns.parse_source('listen:8093') == ('listen', '0.0.0.0', 8093)
    assert ns.parse_source('listen:127.0.0.1:9000') == ('listen', '127.0.0.1', 9000)
    assert ns.parse_source('http://host.docker.internal:8094') == ('pull', 'host.docker.internal', 8094)
    assert ns.parse_source('10.0.0.2') == ('pull', '10.0.0.2', 8094)


def test_software_camera_gives_real_rs_frames_with_calibration():
    cam = ns.SoftwareCamera(META)
    try:
        color, depth = images(2)
        depth[:] = 2900
        fs = cam.frameset(frame_header(7, 'raw', 'raw', b'', b''), color, depth)
        d, c = fs.get_depth_frame(), fs.get_color_frame()
        assert c.get_frame_number() == 7 and d.get_frame_number() == 7
        assert np.array_equal(np.asanyarray(c.get_data()), color)
        assert d.get_distance(32, 24) == pytest.approx(2.9)
        assert d.get_frame_timestamp_domain() == rs.timestamp_domain.system_time
        gen, fps, di, ci, c2d, d2c, scale = cam.info(3)
        assert (gen, fps, scale) == (3, 30, 0.001) and (di.width, ci.fx) == (W, 50.0)
        assert d2c.translation[0] == pytest.approx(0.059) and c2d.translation[0] == pytest.approx(-0.059)
        px = rs.rs2_project_color_pixel_to_depth_pixel(d.get_data(), scale, .15, 6.0, di, ci, c2d, d2c, [32., 24.])
        assert px[0] == pytest.approx(32 - 50 * 0.059 / 2.9, abs=0.6) and px[1] == pytest.approx(24, abs=0.6)
    finally:
        cam.close()


def test_push_send_loop_to_listening_capture_network():
    """The streamer's real push loop -> the tracker's capture_network (listen mode) -> mailbox items."""
    port = socket.socket(); port.bind(('127.0.0.1', 0)); free = port.getsockname()[1]; port.close()
    latest, stop = srv.Latest(), threading.Event()
    latest.set_meta(dict(META))
    items, statuses = [], []
    mailbox = types.SimpleNamespace(put=items.append)
    status = types.SimpleNamespace(put=statuses.append)
    log = types.SimpleNamespace(info=lambda *a: None, warning=lambda *a: None)
    args = types.SimpleNamespace(camera_source=f'listen:127.0.0.1:{free}', push=f'127.0.0.1:{free}',
                                 color='raw', depth='zlib', jpeg_quality=95)
    rx = threading.Thread(target=ns.capture_network, args=(args, mailbox, status, stop, log), daemon=True)
    rx.start()
    stats = {'push_counter': srv.Counter()}
    tx = threading.Thread(target=srv.push_loop, args=(args, latest, stop, stats), daemon=True)
    tx.start()
    color, depth = images(3)
    deadline = time.time() + 10
    n = 0
    while time.time() < deadline and len([i for i in items if i]) < 5:
        n += 1
        latest.put({'type': 'frame', 'generation': 1, 'unix_s': time.time(), 'color_frame': n, 'depth_frame': n,
                    'color_ts_ms': n * 33.3, 'depth_ts_ms': n * 33.3, 'color_domain': 1, 'depth_domain': 1,
                    'color_shape': [H, W, 3], 'depth_shape': [H, W], 'color': color, 'depth': depth})
        time.sleep(0.03)
    stop.set()
    got = [i for i in items if i]
    assert len(got) >= 5
    mono, unix, fs, info = got[-1]
    assert abs(time.time() - unix) < 1.0 and mono <= time.monotonic()
    assert np.array_equal(np.asanyarray(fs.get_depth_frame().get_data()), depth)
    assert np.array_equal(np.asanyarray(fs.get_color_frame().get_data()), color)
    assert info[0] == 1 and any(s.startswith('LIVE ') for s in statuses)
    rx.join(timeout=5)
    tx.join(timeout=5)
