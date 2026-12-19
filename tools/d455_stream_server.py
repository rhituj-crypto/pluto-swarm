#!/usr/bin/env python3
"""D455 camera streamer: colour + lossless 16-bit depth + calibration over the network (tag netcam, 2026-12-05).

Second camera pipeline for running the swarm INSIDE Docker (Windows or Ubuntu), where the container cannot open the
USB camera. The default pipeline is unchanged: ./run_d455_tracker.sh on the host with the camera over USB.

    host (Windows / Ubuntu, camera on USB)                     Docker container
    d455_stream_server.py  --push 127.0.0.1:8093  --TCP-->    tracker (--camera-source listen:8093)
      colour bgr8 + depth z16 + intrinsics/extrinsics          the SAME detection / localization code
                                                               -> the same ROS topics -> hardware mission

Needs only Python 3 + numpy + pyrealsense2 (pip install pyrealsense2 numpy; opencv-python optional: preview page,
compressed colour). Nothing of the tracker or the swarm code is needed on the host.

    python d455_stream_server.py --push 127.0.0.1:8093          # send to the container (default way)
    python d455_stream_server.py                                # pull mode only: the tracker connects to :8094
    python d455_stream_server.py --probe-only                   # do NOT open the camera: browser depth probe page

Web page on http://127.0.0.1:8094/ : live colour + depth preview, stream numbers.
    /meta.json   camera calibration (intrinsics, extrinsics, depth scale)
    /stream      the binary frame stream (pull mode; ?color=raw|png|jpg&depth=raw|zlib|png)
    /probe       browser experiment: can THIS browser read 16-bit D455 depth? (close the streamer's camera first:
                 run with --probe-only)

Wire format (one message after another, both modes):  b'D4F1' + uint32 LE header length + header JSON + payloads.
    header {"type": "meta", ...}                       calibration; sent first and after every camera reconnect
    header {"type": "frame", "color_len", "depth_len", "color_codec", "depth_codec", ...}  then colour, then depth
Only ONE program may use the camera: stop ./run_d455_tracker.sh before starting this (and the other way round).
"""
import argparse
import json
import logging
import socket
import struct
import threading
import time
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

try:
    import cv2
except ImportError:                     # preview page and png/jpg codecs need opencv; raw/zlib do not
    cv2 = None

MAGIC = b'D4F1'
COLOR_CODECS = ('raw', 'png', 'jpg')
DEPTH_CODECS = ('raw', 'zlib', 'png')
log = logging.getLogger('d455_stream')


# ------------------------------------------------------------------ encoding (also used by the receiver's tests)
def pack(header, *payloads):
    head = json.dumps(header, separators=(',', ':')).encode()
    return b''.join([MAGIC, struct.pack('<I', len(head)), head, *payloads])


def encode_color(img, codec, jpeg_quality=95):
    if codec == 'raw':
        return np.ascontiguousarray(img).tobytes()
    if cv2 is None:
        raise ValueError(f'colour codec {codec} needs opencv-python')
    if codec == 'png':
        ok, buf = cv2.imencode('.png', img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    else:
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(jpeg_quality)])
    if not ok:
        raise ValueError(f'colour {codec} encode failed')
    return buf.tobytes()


def encode_depth(depth, codec):
    raw = np.ascontiguousarray(depth, dtype='<u2')
    if codec == 'raw':
        return raw.tobytes()
    if codec == 'zlib':
        return zlib.compress(raw.tobytes(), 1)
    if cv2 is None:
        raise ValueError('depth codec png needs opencv-python')
    ok, buf = cv2.imencode('.png', raw, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok:
        raise ValueError('depth png encode failed')
    return buf.tobytes()


# ------------------------------------------------------------------ camera
def intrinsics_dict(i):
    return {'width': i.width, 'height': i.height, 'fx': i.fx, 'fy': i.fy, 'ppx': i.ppx, 'ppy': i.ppy,
            'model': int(i.model), 'model_name': str(i.model), 'coeffs': list(i.coeffs)}


def extrinsics_dict(e):
    return {'rotation': list(e.rotation), 'translation': list(e.translation)}


class Latest:
    """Newest camera frame + calibration, shared by every client (old frames are dropped, never queued)."""

    def __init__(self):
        self.cond = threading.Condition()
        self.seq = 0
        self.frame = None           # dict: header fields + 'color' / 'depth' numpy arrays
        self.meta = None
        self.status = 'starting'
        self.encoded = {}           # (seq, codec) -> bytes, so several clients encode once

    def put(self, frame):
        with self.cond:
            self.seq += 1
            self.frame = frame
            self.encoded = {}
            self.cond.notify_all()

    def set_meta(self, meta):
        with self.cond:
            self.meta = meta
            self.cond.notify_all()

    def wait_newer(self, seq, timeout):
        with self.cond:
            if self.seq == seq:
                self.cond.wait(timeout)
            return self.seq, self.frame, self.meta

    def encoded_part(self, seq, kind, codec, frame, jpeg_quality):
        key = (seq, kind, codec)
        with self.cond:
            if key in self.encoded:
                return self.encoded[key]
        data = (encode_color(frame['color'], codec, jpeg_quality) if kind == 'color'
                else encode_depth(frame['depth'], codec))
        with self.cond:
            if self.seq == seq:
                self.encoded[key] = data
        return data


def camera_profiles(args):
    """Same order as the tracker's --long-range --fps 60 start (run_d455_tracker.sh): RGB detail first."""
    if args.width:
        return [(args.width, args.height, args.depth_width or args.width, args.depth_height or args.height, args.fps)]
    return [(1280, 720, 1280, 720, 30), (1280, 720, 480, 270, 15), (1280, 720, 848, 480, 10),
            (848, 480, 848, 480, 30), (640, 480, 640, 480, 30), (640, 480, 640, 480, 15)]


def configure_rgb(device, args, fps):
    """The tracker's configure_rgb: SDK-native RGB exposure / gain, or auto exposure with frame-rate priority at 60."""
    import pyrealsense2 as rs
    sensor = device.first_color_sensor()
    exposure, gain = args.rgb_exposure, args.rgb_gain
    sensor.set_option(rs.option.enable_auto_exposure, float(exposure is None))
    priority = rs.option.auto_exposure_priority
    if exposure is None and sensor.supports(priority):
        sensor.set_option(priority, 0 if fps == 60 else sensor.get_option_range(priority).default)
    for option, value in ((rs.option.exposure, exposure), (rs.option.gain, gain)):
        if value is not None:
            sensor.set_option(option, value)


def capture(args, latest, stop):
    import pyrealsense2 as rs
    generation = 0
    while not stop.is_set():
        if not len(rs.context().query_devices()):
            latest.status = 'no RealSense camera found'
            stop.wait(1)
            continue
        pipeline = profile = None
        for w, h, dw, dh, fps in camera_profiles(args):
            try:
                pipeline = rs.pipeline()
                cfg = rs.config()
                cfg.enable_stream(rs.stream.depth, dw, dh, rs.format.z16, fps)
                cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
                profile = pipeline.start(cfg)
                break
            except RuntimeError as exc:
                log.warning('colour %sx%s depth %sx%s @%s failed: %s', w, h, dw, dh, fps, exc)
                pipeline = None
        if pipeline is None:
            latest.status = 'no usable stream profile'
            stop.wait(1)
            continue
        generation += 1
        try:
            device = profile.get_device()
            try:
                configure_rgb(device, args, fps)
            except (RuntimeError, ValueError) as exc:
                log.warning('RGB settings not applied: %s', exc)
            depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            meta = {'type': 'meta', 'generation': generation, 'fps': fps,
                    'depth_intrinsics': intrinsics_dict(depth.intrinsics),
                    'color_intrinsics': intrinsics_dict(color.intrinsics),
                    'depth_to_color': extrinsics_dict(depth.get_extrinsics_to(color)),
                    'color_to_depth': extrinsics_dict(color.get_extrinsics_to(depth)),
                    'depth_scale': device.first_depth_sensor().get_depth_scale(),
                    'device': device.get_info(rs.camera_info.name),
                    'serial': device.get_info(rs.camera_info.serial_number),
                    'firmware': device.get_info(rs.camera_info.firmware_version),
                    'host_unix_s': time.time()}
            latest.set_meta(meta)
            latest.status = f'LIVE colour {w}x{h} depth {dw}x{dh} @{fps}'
            log.info('camera %s serial %s: %s', meta['device'], meta['serial'], latest.status)
            last = None
            while not stop.is_set():
                frames = pipeline.wait_for_frames(1500)
                d, c = frames.get_depth_frame(), frames.get_color_frame()
                if not (d and c) or c.get_frame_number() == last:
                    continue
                last = c.get_frame_number()
                latest.put({'type': 'frame', 'generation': generation, 'unix_s': time.time(),
                            'color_frame': c.get_frame_number(), 'depth_frame': d.get_frame_number(),
                            'color_ts_ms': c.get_timestamp(), 'depth_ts_ms': d.get_timestamp(),
                            'color_domain': int(c.get_frame_timestamp_domain()),
                            'depth_domain': int(d.get_frame_timestamp_domain()),
                            'color_shape': [c.get_height(), c.get_width(), 3],
                            'depth_shape': [d.get_height(), d.get_width()],
                            'color': np.asanyarray(c.get_data()).copy(),
                            'depth': np.asanyarray(d.get_data()).copy()})
        except Exception:
            log.exception('camera stream interrupted')
            latest.status = 'camera stream interrupted: reconnecting'
        finally:
            try:
                pipeline.stop()
            except RuntimeError:
                pass
        stop.wait(0.5)


# ------------------------------------------------------------------ sending
class Counter:
    def __init__(self):
        self.frames = self.bytes = 0
        self.t0 = time.monotonic()

    def rate(self):
        dt = max(1e-3, time.monotonic() - self.t0)
        return self.frames / dt, self.bytes / dt / 1e6


def send_loop(write, latest, stop, color_codec, depth_codec, jpeg_quality, counter):
    """Write meta, then the newest frames, to one client until it fails. Never queues old frames."""
    seq, sent_gen = 0, None
    while not stop.is_set():
        new_seq, frame, meta = latest.wait_newer(seq, 1.0)
        if meta is not None and meta['generation'] != sent_gen:
            write(pack(meta))
            sent_gen = meta['generation']
        if new_seq == seq or frame is None or frame['generation'] != sent_gen:
            continue
        seq = new_seq
        color = latest.encoded_part(seq, 'color', color_codec, frame, jpeg_quality)
        depth = latest.encoded_part(seq, 'depth', depth_codec, frame, jpeg_quality)
        header = {k: v for k, v in frame.items() if k not in ('color', 'depth')}
        header.update(color_codec=color_codec, depth_codec=depth_codec, color_len=len(color),
                      depth_len=len(depth), send_unix_s=time.time())
        write(pack(header, color, depth))
        counter.frames += 1
        counter.bytes += len(color) + len(depth)


def push_loop(args, latest, stop, stats):
    host, _, port = args.push.rpartition(':')
    while not stop.is_set():
        try:
            with socket.create_connection((host or '127.0.0.1', int(port)), timeout=3) as s:
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                s.settimeout(5)
                stats['push'] = f'connected to {args.push}'
                log.info('push: connected to %s', args.push)
                send_loop(s.sendall, latest, stop, args.color, args.depth, args.jpeg_quality, stats['push_counter'])
        except OSError as exc:
            stats['push'] = f'waiting for the receiver at {args.push} ({exc.__class__.__name__})'
        stats['push_counter'] = Counter()
        stop.wait(1)


# ------------------------------------------------------------------ web page
PAGE = """<!doctype html><meta charset=utf-8><title>D455 streamer</title>
<style>body{font:14px system-ui;margin:16px;background:#111;color:#ddd}img{max-width:48%;margin:4px;background:#000}
code{color:#9cf}</style><h3>D455 streamer</h3><pre id=s>...</pre>
<img id=c><img id=d><p>Browser depth experiment: <a href=/probe style=color:#9cf>/probe</a>
(needs the camera free: run the streamer with <code>--probe-only</code>)</p>
<script>
async function tick(){try{const r=await fetch('/status.json');document.getElementById('s').textContent=
JSON.stringify(await r.json(),null,1);}catch(e){}
const t=Date.now();document.getElementById('c').src='/color.jpg?'+t;document.getElementById('d').src='/depth.jpg?'+t;}
setInterval(tick,700);tick();</script>"""


def make_handler(args, latest, stop, stats, probe_html):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            url = urlparse(self.path)
            if url.path == '/':
                return self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
            if url.path == '/probe':
                return self._send(200, probe_html, 'text/html; charset=utf-8')
            if url.path == '/status.json':
                fr = latest.frame
                fps, mbs = stats['pull_counter'].rate()
                pfps, pmbs = stats['push_counter'].rate()
                body = {'camera': latest.status, 'frames': latest.seq,
                        'frame_age_s': None if fr is None else round(time.time() - fr['unix_s'], 3),
                        'push': stats.get('push', 'off'), 'push_fps': round(pfps, 1), 'push_MBps': round(pmbs, 1),
                        'pull_fps': round(fps, 1), 'pull_MBps': round(mbs, 1),
                        'codecs': {'color': args.color, 'depth': args.depth}}
                return self._send(200, json.dumps(body).encode(), 'application/json')
            if url.path == '/meta.json':
                if latest.meta is None:
                    return self._send(503, b'{"error":"camera not open"}', 'application/json')
                return self._send(200, json.dumps(latest.meta).encode(), 'application/json')
            if url.path in ('/color.jpg', '/depth.jpg'):
                fr = latest.frame
                if fr is None or cv2 is None:
                    return self._send(404, b'no frame (or opencv-python missing)', 'text/plain')
                if url.path == '/color.jpg':
                    img = fr['color']
                else:
                    m = latest.meta or {}
                    metres = fr['depth'].astype(np.float32) * float(m.get('depth_scale', 0.001))
                    img = cv2.applyColorMap(np.clip(metres / 4.0 * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
                    img[fr['depth'] == 0] = 0
                img = cv2.resize(img, (640, int(640 * img.shape[0] / img.shape[1])))
                return self._send(200, cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(),
                                  'image/jpeg')
            if url.path == '/stream':
                q = parse_qs(url.query)
                color_codec = q.get('color', [args.color])[0]
                depth_codec = q.get('depth', [args.depth])[0]
                if color_codec not in COLOR_CODECS or depth_codec not in DEPTH_CODECS:
                    return self._send(400, b'bad codec', 'text/plain')
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                stats['pull_counter'] = Counter()
                try:
                    send_loop(self.wfile.write, latest, stop, color_codec, depth_codec, args.jpeg_quality,
                              stats['pull_counter'])
                except OSError:
                    pass
                return None
            return self._send(404, b'not found', 'text/plain')
    return Handler


def main(argv=None):
    import os
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--bind', default='127.0.0.1', help='web page / pull address (default 127.0.0.1 = this PC only)')
    p.add_argument('--port', type=int, default=8094, help='web page / pull port (default 8094)')
    p.add_argument('--push', default='', help='HOST:PORT of the receiving tracker, e.g. 127.0.0.1:8093 (Docker)')
    p.add_argument('--color', choices=COLOR_CODECS, default='raw',
                   help='colour codec: raw (default, exact pixels), png (lossless, slower), jpg (lossy: tag decoding)')
    p.add_argument('--depth', choices=DEPTH_CODECS, default='zlib', help='depth codec, all lossless (default zlib)')
    p.add_argument('--jpeg-quality', type=int, default=95)
    p.add_argument('--width', type=int, default=0, help='force one colour profile (default: the tracker order)')
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--depth-width', type=int, default=0)
    p.add_argument('--depth-height', type=int, default=0)
    p.add_argument('--fps', type=int, default=30)
    p.add_argument('--rgb-exposure', type=float, help='manual RGB exposure (SDK units), like the tracker')
    p.add_argument('--rgb-gain', type=float)
    p.add_argument('--probe-only', action='store_true', help='do not open the camera: serve the browser depth probe')
    args = p.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    if (args.color != 'raw' or args.depth == 'png') and cv2 is None:
        p.error('png / jpg codecs need opencv-python (pip install opencv-python)')
    probe_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'd455_browser_probe.html')
    try:
        probe_html = open(probe_path, 'rb').read()
    except OSError:
        probe_html = b'd455_browser_probe.html not found next to this script'
    latest, stop = Latest(), threading.Event()
    stats = {'pull_counter': Counter(), 'push_counter': Counter()}
    threads = []
    if args.probe_only:
        latest.status = 'probe-only: camera NOT opened by the streamer'
    else:
        threads.append(threading.Thread(target=capture, args=(args, latest, stop), daemon=True, name='capture'))
        if args.push:
            threads.append(threading.Thread(target=push_loop, args=(args, latest, stop, stats), daemon=True,
                                            name='push'))
    for t in threads:
        t.start()
    server = ThreadingHTTPServer((args.bind, args.port), make_handler(args, latest, stop, stats, probe_html))
    server.daemon_threads = True
    print(f'D455 streamer: page http://{args.bind}:{args.port}/'
          + (f'  ·  probe http://{args.bind}:{args.port}/probe' if args.probe_only else '')
          + (f'  ·  pushing to {args.push}' if args.push else '  ·  pull: /stream')
          + f'  ·  codecs colour {args.color} depth {args.depth}  ·  Ctrl+C stops', flush=True)
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        for t in threads:
            t.join(timeout=3)


if __name__ == '__main__':
    main()
