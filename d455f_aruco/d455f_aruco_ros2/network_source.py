"""Camera frames from the network instead of USB (tag netcam, 2026-12-05).

The tracker's default camera is the D455 on USB (capture() in d455f_aruco_swarm.py, unchanged). With
--camera-source this module feeds it instead from tools/d455_stream_server.py (repo root), e.g. when the tracker
runs inside Docker and the camera is plugged into the Windows / Ubuntu host:

    --camera-source listen:8093            wait for the streamer to connect (streamer --push HOST:8093)  [Docker]
    --camera-source http://HOST:8094       connect to the streamer (pull mode)

Received colour (bgr8) and 16-bit depth are injected into a librealsense software device that carries the
camera's real intrinsics, extrinsics and depth scale, so the tracker gets genuine pyrealsense2 frames
(get_data, get_timestamp, rs2_project_color_pixel_to_depth_pixel ...) and runs exactly the same code.
The mailbox item is the same as capture(): (capture monotonic, capture unix time, frameset, info).
"""
import json
import socket
import struct
import time
import zlib
from urllib.parse import urlparse

import numpy as np
import pyrealsense2 as rs

MAGIC = b'D4F1'
MAX_HEADER = 1 << 20
MAX_PAYLOAD = 64 << 20
CLOCK_TRUST_S = (-0.05, 0.5)     # network delay outside this = the two clocks differ -> do not trust them


class FrameSet:
    """What the tracker asks of a pyrealsense2 frameset."""

    def __init__(self, depth, color):
        self._depth, self._color = depth, color

    def get_depth_frame(self):
        return self._depth

    def get_color_frame(self):
        return self._color


def make_intrinsics(d):
    i = rs.intrinsics()
    i.width, i.height = int(d['width']), int(d['height'])
    i.fx, i.fy, i.ppx, i.ppy = float(d['fx']), float(d['fy']), float(d['ppx']), float(d['ppy'])
    i.model = rs.distortion(int(d['model']))
    i.coeffs = [float(c) for c in d['coeffs']]
    return i


def make_extrinsics(d):
    e = rs.extrinsics()
    e.rotation = [float(v) for v in d['rotation']]
    e.translation = [float(v) for v in d['translation']]
    return e


class SoftwareCamera:
    """librealsense software device with the streamer's calibration; turns numpy frames into rs frames."""

    def __init__(self, meta):
        self.meta = meta
        fps = int(meta['fps'])
        di, ci = make_intrinsics(meta['depth_intrinsics']), make_intrinsics(meta['color_intrinsics'])
        self.scale = float(meta['depth_scale'])
        self.device = rs.software_device()
        self.depth_sensor = self.device.add_sensor('Depth')
        self.color_sensor = self.device.add_sensor('Color')
        ds = rs.video_stream()
        ds.type, ds.index, ds.uid, ds.fps, ds.bpp, ds.fmt = rs.stream.depth, 0, 0, fps, 2, rs.format.z16
        ds.width, ds.height, ds.intrinsics = di.width, di.height, di
        cs = rs.video_stream()
        cs.type, cs.index, cs.uid, cs.fps, cs.bpp, cs.fmt = rs.stream.color, 0, 1, fps, 3, rs.format.bgr8
        cs.width, cs.height, cs.intrinsics = ci.width, ci.height, ci
        self.depth_profile = self.depth_sensor.add_video_stream(ds).as_video_stream_profile()
        self.color_profile = self.color_sensor.add_video_stream(cs).as_video_stream_profile()
        self.depth_profile.register_extrinsics_to(self.color_profile, make_extrinsics(meta['depth_to_color']))
        self.color_profile.register_extrinsics_to(self.depth_profile, make_extrinsics(meta['color_to_depth']))
        self.depth_queue = rs.frame_queue(2, keep_frames=True)
        self.color_queue = rs.frame_queue(2, keep_frames=True)
        self.depth_sensor.open(self.depth_profile)
        self.color_sensor.open(self.color_profile)
        self.depth_sensor.start(self.depth_queue)
        self.color_sensor.start(self.color_queue)

    def info(self, generation):
        """The tracker's info tuple: (generation, fps, depth intr, colour intr, c2d, d2c, depth scale)."""
        return (generation, int(self.meta['fps']), self.depth_profile.intrinsics, self.color_profile.intrinsics,
                self.color_profile.get_extrinsics_to(self.depth_profile),
                self.depth_profile.get_extrinsics_to(self.color_profile), self.scale)

    def frameset(self, header, color, depth):
        for sensor, profile, queue, pixels, bpp, number, ts, domain in (
                (self.depth_sensor, self.depth_profile, self.depth_queue, depth, 2,
                 header['depth_frame'], header['depth_ts_ms'], header['depth_domain']),
                (self.color_sensor, self.color_profile, self.color_queue, color, 3,
                 header['color_frame'], header['color_ts_ms'], header['color_domain'])):
            f = rs.software_video_frame()
            f.pixels = pixels
            f.bpp = bpp
            f.stride = pixels.shape[1] * bpp
            f.timestamp = float(ts)
            f.domain = rs.timestamp_domain(int(domain))
            f.frame_number = int(number)
            f.profile = profile
            if bpp == 2:
                f.depth_units = self.scale
            sensor.on_video_frame(f)
        depth_frame = self.depth_queue.wait_for_frame(1000).as_depth_frame()
        color_frame = self.color_queue.wait_for_frame(1000).as_video_frame()
        return FrameSet(depth_frame, color_frame)

    def close(self):
        for sensor in (self.depth_sensor, self.color_sensor):
            try:
                sensor.stop()
                sensor.close()
            except RuntimeError:
                pass


# ------------------------------------------------------------------ wire format (see tools/d455_stream_server.py)
def read_exact(sock, n):
    buf = bytearray(n)
    view, got = memoryview(buf), 0
    while got < n:
        k = sock.recv_into(view[got:], n - got)
        if not k:
            raise ConnectionError('stream closed')
        got += k
    return bytes(buf)


def read_message(sock):
    if read_exact(sock, 4) != MAGIC:
        raise ConnectionError('not a D455 stream (bad magic)')
    (size,) = struct.unpack('<I', read_exact(sock, 4))
    if size > MAX_HEADER:
        raise ConnectionError('header too large')
    header = json.loads(read_exact(sock, size))
    if header.get('type') != 'frame':
        return header, None, None
    lens = int(header['color_len']), int(header['depth_len'])
    if max(lens) > MAX_PAYLOAD:
        raise ConnectionError('payload too large')
    return header, read_exact(sock, lens[0]), read_exact(sock, lens[1])


def decode_color(header, data):
    h, w, ch = header['color_shape']
    codec = header['color_codec']
    if codec == 'raw':
        return np.frombuffer(data, np.uint8).reshape(h, w, ch)
    import cv2
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None or img.shape != (h, w, ch):
        raise ValueError('colour decode failed')
    return img


def decode_depth(header, data):
    h, w = header['depth_shape']
    codec = header['depth_codec']
    if codec == 'raw':
        raw = data
    elif codec == 'zlib':
        raw = zlib.decompress(data)
    else:
        import cv2
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None or img.shape != (h, w) or img.dtype != np.uint16:
            raise ValueError('depth decode failed')
        return img
    return np.frombuffer(raw, '<u2').reshape(h, w)


def parse_source(text):
    """'listen:8093' | 'listen:0.0.0.0:8093' | 'http://host:8094' | 'host:8094' -> (mode, host, port)."""
    text = text.strip()
    if text.startswith('listen:'):
        rest = text[len('listen:'):]
        host, _, port = rest.rpartition(':')
        return 'listen', host or '0.0.0.0', int(port)
    url = urlparse(text if '://' in text else 'http://' + text)
    return 'pull', url.hostname or '127.0.0.1', int(url.port or 8094)


def connections(args, stop, status, log):
    """Yield connected sockets, forever (until stop): one at a time, reconnecting / re-listening after a loss."""
    mode, host, port = parse_source(args.camera_source)
    if mode == 'listen':
        server = socket.create_server((host, port), reuse_port=False)
        server.settimeout(1.0)
        log.info('network camera: waiting for d455_stream_server.py --push on %s:%s', host, port)
        try:
            while not stop.is_set():
                status.put(f'RECONNECTING: waiting for the camera streamer on :{port}')
                try:
                    sock, peer = server.accept()
                except socket.timeout:
                    continue
                log.info('network camera: streamer connected from %s:%s', *peer[:2])
                yield sock
        finally:
            server.close()
    else:
        while not stop.is_set():
            status.put(f'RECONNECTING: connecting to the camera streamer {host}:{port}')
            try:
                sock = socket.create_connection((host, port), timeout=3)
                sock.sendall(f'GET /stream HTTP/1.0\r\nHost: {host}\r\n\r\n'.encode())
                head = b''
                while b'\r\n\r\n' not in head:
                    chunk = sock.recv(1)
                    if not chunk or len(head) > 4096:
                        raise ConnectionError('no HTTP answer')
                    head += chunk
                if b' 200 ' not in head.split(b'\r\n', 1)[0]:
                    raise ConnectionError(head.split(b'\r\n', 1)[0].decode(errors='replace'))
                log.info('network camera: pulling from %s:%s', host, port)
                yield sock
            except OSError as exc:
                log.warning('network camera %s:%s: %s', host, port, exc)
                stop.wait(1)


def capture_network(args, mailbox, status, stop, log):
    """Drop-in for d455f_aruco_swarm.capture(): same mailbox items, same status texts ('LIVE ...' when streaming)."""
    generation = 0
    clock_warned = False
    for sock in connections(args, stop, status, log):
        camera = None
        frames = bytes_in = 0
        t_report = time.monotonic()
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(3.0)
            while not stop.is_set():
                header, color_data, depth_data = read_message(sock)
                if header.get('type') == 'meta':
                    if camera is not None:
                        camera.close()
                        mailbox.put(None)
                    camera = SoftwareCamera(header)
                    generation += 1          # the tracker resets its floor calibration on a new generation
                    info = camera.info(generation)
                    ci, di = header['color_intrinsics'], header['depth_intrinsics']
                    live = (f"LIVE {ci['width']}x{ci['height']}@{header['fps']} | depth {di['width']}x{di['height']}"
                            f" | network {args.camera_source}")
                    status.put(live)
                    log.info('network camera: %s serial %s fw %s, depth scale %s, %s', header.get('device'),
                             header.get('serial'), header.get('firmware'), header['depth_scale'], live)
                    continue
                if header.get('type') != 'frame' or camera is None:
                    continue
                received_mono, received_unix = time.monotonic(), time.time()
                color = decode_color(header, color_data)
                depth = decode_depth(header, depth_data)
                frameset = camera.frameset(header, color, depth)
                # Camera age must include the network: use the streamer's capture time when the clocks agree.
                delay = received_unix - float(header['unix_s'])
                if CLOCK_TRUST_S[0] <= delay <= CLOCK_TRUST_S[1]:
                    delay = max(0.0, delay)
                else:
                    if not clock_warned:
                        log.warning('network camera: host and container clocks differ by %.3f s; camera age '
                                    'now counts from the streamer send time only', delay)
                        clock_warned = True
                    delay = max(0.0, float(header.get('send_unix_s', header['unix_s'])) - float(header['unix_s']))
                mailbox.put((received_mono - delay, received_unix - delay, frameset, info))
                frames += 1
                bytes_in += len(color_data) + len(depth_data)
                now = time.monotonic()
                if now - t_report >= 10:
                    log.info('network camera: %.1f fps, %.1f MB/s, last delay %.0f ms',
                             frames / (now - t_report), bytes_in / (now - t_report) / 1e6, delay * 1e3)
                    frames = bytes_in = 0
                    t_report = now
        except (OSError, ValueError, KeyError, json.JSONDecodeError, RuntimeError) as exc:
            log.warning('network camera stream lost: %s', exc)
            status.put('RECONNECTING: network camera stream lost')
            mailbox.put(None)
        finally:
            try:
                sock.close()
            except OSError:
                pass
            if camera is not None:
                camera.close()
