"""Opt-in, read-only browser video of the D455f tracker (2026-12-05, tag dashboard3_111346).

Started only by `--preview-port N` (d455f_aruco_swarm.py / d455f_aruco_localization.py / tracker_node). Off by default.

    GET /                       small page with both streams
    GET /preview/color.mjpg     annotated colour (MJPEG). The tracker's own annotated image when it draws one; with
                                --headless the raw colour frame plus the marker outlines from the newest tracker event
    GET /preview/depth.mjpg     depth as a colour map (near = red, far = blue, no depth = black)
    GET /preview/color.jpg      one JPEG (newest), /preview/depth.jpg likewise
    GET /preview/status.json    viewers, encode rate, frame age, annotated or not, depth available, camera health

How it stays off the tracking path:
  * It READS the tracker's existing latest-value mailboxes (capture -> `incoming`, process -> `outgoing`, `status`).
    The capture, process and main loops make no extra call per frame and never wait for the preview.
  * One encoder thread copies the newest frame, scales it down and JPEG-encodes it, at most --preview-fps times a
    second and only while at least one viewer is connected. No viewer = it sleeps.
  * Every viewer gets only the NEWEST encoded frame: a slow viewer skips frames, nothing queues up. A send that blocks
    longer than SEND_TIMEOUT_S ends that viewer. Closing the browser ends its handler thread and nothing else.
  * Any error in the preview is logged and the preview stops; the tracker keeps running.
Binds 127.0.0.1 by default (--preview-host 0.0.0.0 to view it from another machine). GET only; there is no control.
"""
from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import cv2
import numpy as np

SEND_TIMEOUT_S = 2.0
NO_VIEWER_SLEEP_S = 0.2
DEPTH_NEAR_M, DEPTH_FAR_M = 0.3, 4.0
BOUNDARY = 'plutopreviewframe'

PAGE = """<!doctype html><meta charset="utf-8"><title>D455f preview (read-only)</title>
<style>body{background:#111;color:#ccc;font:14px sans-serif;margin:12px}img{max-width:49%;background:#000}</style>
<p>D455f tracker preview, read-only. Closing this page does not affect tracking. <a href="/preview/status.json">status</a></p>
<img src="/preview/color.mjpg" alt="colour"> <img src="/preview/depth.mjpg" alt="depth">"""


def depth_colormap(raw: np.ndarray, scale: float, near: float = DEPTH_NEAR_M, far: float = DEPTH_FAR_M) -> np.ndarray:
    """z16 depth -> BGR colour map; pixels without depth (0) are black."""
    metres = raw.astype(np.float32) * float(scale)
    norm = np.clip((far - metres) / max(far - near, 1e-6), 0.0, 1.0)      # near = 1 (red), far = 0 (blue)
    img = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_JET)
    img[raw == 0] = 0
    return img


def draw_event(image: np.ndarray, event: dict | None, note: str) -> np.ndarray:
    """Headless tracker: outline the markers of the newest event on the raw colour frame (display only)."""
    for rec in (event or {}).get('drones') or ():
        corners = rec.get('corners_px')
        if not corners:
            continue
        pts = np.rint(np.asarray(corners, dtype=np.float32)).astype(np.int32)
        ok = bool(rec.get('verified'))
        cv2.polylines(image, [pts], True, (0, 220, 0) if ok else (0, 180, 255), 2)
        cv2.putText(image, f"{rec.get('id')} {rec.get('status', '')}", tuple(int(v) for v in pts[0]), 0, .5,
                    (255, 255, 255), 1)
    cv2.putText(image, note, (10, 22), 0, .55, (0, 200, 255), 2)
    return image


class PreviewStream:
    """Encoder thread + HTTP server. `incoming`, `outgoing`, `status` are the tracker's Latest() mailboxes."""

    def __init__(self, incoming, outgoing, status, *, host='127.0.0.1', port=8092, fps=10.0, width=640,
                 quality=70, log=None):
        if not 0 < port < 65536:
            raise ValueError('preview port must be 1..65535')
        if not fps > 0:
            raise ValueError('preview fps must be > 0')
        self.incoming, self.outgoing, self.status = incoming, outgoing, status
        self.host, self.port, self.period = host, int(port), 1.0 / float(fps)
        self.width, self.quality, self.log = int(width), int(quality), log
        self.cond = threading.Condition()
        self.frames = {'color': (0, None, None), 'depth': (0, None, None)}     # kind -> (seq, jpeg, wall time)
        self.viewers = {'color': 0, 'depth': 0}
        self.encoded = {'color': 0, 'depth': 0}
        self.annotated = False
        self.depth_available = None
        self.frame_age_s = None
        self.error = None
        self.encode_fps = 0.0
        self.stop = threading.Event()
        self.server = None
        self._threads = []

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self.server = ThreadingHTTPServer((self.host, self.port), _handler(self))
        self.server.daemon_threads = True
        self._threads = [threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': 0.5},
                                          name='preview-http', daemon=True),
                         threading.Thread(target=self._encode_loop, name='preview-encode', daemon=True)]
        for t in self._threads:
            t.start()
        return self

    def close(self):
        self.stop.set()
        with self.cond:
            self.cond.notify_all()
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()

    @property
    def url(self):
        return f'http://{self.host}:{self.port}/'

    # ------------------------------------------------------------------ viewers
    def add_viewer(self, kind):
        with self.cond:
            self.viewers[kind] += 1
            self.cond.notify_all()

    def remove_viewer(self, kind):
        with self.cond:
            self.viewers[kind] -= 1

    def newest(self, kind, after_seq, timeout):
        """Wait up to `timeout` for a frame newer than `after_seq`; return (seq, jpeg) of the NEWEST one or None."""
        with self.cond:
            end = time.monotonic() + timeout
            while not self.stop.is_set():
                seq, jpeg, _ = self.frames[kind]
                if seq > after_seq and jpeg is not None:
                    return seq, jpeg
                left = end - time.monotonic()
                if left <= 0:
                    return None
                self.cond.wait(left)
            return None

    def snapshot(self):
        with self.cond:
            viewers = dict(self.viewers)
            last = {k: v[2] for k, v in self.frames.items()}
        now = time.time()
        _, health = self.status.get()
        return {'ok': self.error is None, 'service': 'd455f-tracker-preview', 'readOnly': True,
                'viewers': viewers, 'encodeFps': round(self.encode_fps, 1), 'maxFps': round(1.0 / self.period, 1),
                'frameAgeS': None if self.frame_age_s is None else round(self.frame_age_s, 3),
                'lastEncodedAgoS': {k: None if t is None else round(now - t, 2) for k, t in last.items()},
                'annotated': self.annotated, 'depthAvailable': self.depth_available,
                'cameraHealth': health, 'error': self.error}

    # ------------------------------------------------------------------ encoder thread
    def _wanted(self):
        with self.cond:
            return [k for k, n in self.viewers.items() if n > 0]

    def _jpeg(self, image):
        h, w = image.shape[:2]
        if w > self.width:
            image = cv2.resize(image, (self.width, max(1, round(h * self.width / w))), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return buf.tobytes() if ok else None

    def _publish(self, kind, jpeg):
        with self.cond:
            seq = self.frames[kind][0] + 1
            self.frames[kind] = (seq, jpeg, time.time())
            self.encoded[kind] += 1
            self.cond.notify_all()

    def encode_once(self, wanted):
        """Encode the newest colour and/or depth frame once (called by the encoder thread; tests call it directly)."""
        _, item = self.outgoing.get()
        display, event = item if item else (None, None)
        _, packet = self.incoming.get()
        color = depth = None
        scale = receipt = None
        if packet is not None:
            receipt, _unix, frames, info = packet
            self.frame_age_s = time.monotonic() - receipt
            # copy what is needed at once and drop the frame references (RealSense frames belong to a small pool)
            if 'color' in wanted and display is None:
                cf = frames.get_color_frame()
                color = np.asanyarray(cf.get_data()).copy() if cf else None
            if 'depth' in wanted:
                df = frames.get_depth_frame()
                depth = np.asanyarray(df.get_data()).copy() if df else None
                try:
                    scale = float(info[6])
                except (TypeError, IndexError, ValueError):
                    scale = 0.001
            del frames, packet
        if 'color' in wanted:
            if display is not None:
                self.annotated = True
                img = display.copy()
            elif color is not None:
                self.annotated = False
                note = 'headless tracker: raw colour + marker outlines'
                if event and event.get('capture_monotonic_s') is not None and receipt is not None:
                    note += f' ({max(receipt - float(event["capture_monotonic_s"]), 0.0) * 1e3:.0f} ms older)'
                img = draw_event(color, event, note)
            else:
                img = None
            if img is not None:
                jpeg = self._jpeg(img)
                if jpeg:
                    self._publish('color', jpeg)
        if 'depth' in wanted:
            self.depth_available = depth is not None
            if depth is not None:
                jpeg = self._jpeg(depth_colormap(depth, scale or 0.001))
                if jpeg:
                    self._publish('depth', jpeg)

    def _encode_loop(self):
        t_last, n, t_rate = 0.0, 0, time.monotonic()
        while not self.stop.is_set():
            wanted = self._wanted()
            if not wanted:
                self.encode_fps = 0.0
                self.stop.wait(NO_VIEWER_SLEEP_S)
                continue
            wait = t_last + self.period - time.monotonic()
            if wait > 0:
                self.stop.wait(wait)
                continue
            t_last = time.monotonic()
            try:
                self.encode_once(wanted)
                n += 1
            except Exception as exc:  # noqa: BLE001  the preview must never take the tracker down
                self.error = f'{type(exc).__name__}: {exc}'
                if self.log is not None:
                    self.log.warning('preview encoder stopped: %s', self.error)
                return
            if t_last - t_rate >= 1.0:
                self.encode_fps, n, t_rate = n / (t_last - t_rate), 0, t_last


def _handler(preview: PreviewStream):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'
        server_version = 'D455fPreview/1'

        def log_message(self, fmt, *args):  # quiet: the tracker console is for tracking
            pass

        def _send(self, code, ctype, data: bytes):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')     # read-only data; lets the dashboard poll it
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path in ('/', '/index.html'):
                return self._send(200, 'text/html; charset=utf-8', PAGE.encode())
            if path == '/preview/status.json':
                return self._send(200, 'application/json', json.dumps(preview.snapshot()).encode())
            for kind in ('color', 'depth'):
                if path == f'/preview/{kind}.jpg':
                    return self._single(kind)
                if path == f'/preview/{kind}.mjpg':
                    return self._mjpeg(kind)
            return self._send(404, 'application/json', b'{"ok":false,"error":"not found"}')

        def _refuse(self):
            self.send_response(405)
            self.send_header('Allow', 'GET')
            self.send_header('Content-Length', '0')
            self.end_headers()

        do_POST = do_PUT = do_DELETE = do_PATCH = _refuse

        def _single(self, kind):
            preview.add_viewer(kind)
            try:
                got = preview.newest(kind, 0, 3.0)
            finally:
                preview.remove_viewer(kind)
            if got is None:
                return self._send(503, 'application/json',
                                  json.dumps({'ok': False, 'error': f'no {kind} frame yet'}).encode())
            return self._send(200, 'image/jpeg', got[1])

        def _mjpeg(self, kind):
            self.close_connection = True
            self.connection.settimeout(SEND_TIMEOUT_S)        # a stuck viewer ends here, never blocks the encoder
            self.send_response(200)
            self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={BOUNDARY}')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Connection', 'close')
            self.end_headers()
            preview.add_viewer(kind)
            seq = 0
            try:
                while not preview.stop.is_set():
                    got = preview.newest(kind, seq, 2.0)
                    if got is None:
                        continue
                    seq, jpeg = got                       # newest only: frames encoded meanwhile are skipped
                    self.wfile.write(f'--{BOUNDARY}\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}'
                                     f'\r\n\r\n'.encode() + jpeg + b'\r\n')
                    self.wfile.flush()
            except (OSError, ValueError):
                pass                                      # browser closed / too slow: only this viewer ends
            finally:
                preview.remove_viewer(kind)

    return Handler


def add_arguments(parser):
    """--preview-* flags (added by d455f_aruco_swarm.parse_args)."""
    parser.add_argument('--preview-port', type=int, default=0,
                        help='Opt-in read-only browser video of the tracker on this port (e.g. 8092); 0 = off (default)')
    parser.add_argument('--preview-host', default='127.0.0.1',
                        help='Address the preview listens on (default 127.0.0.1; 0.0.0.0 = other machines too)')
    parser.add_argument('--preview-fps', type=float, default=10.,
                        help='Most preview frames encoded per second, while someone watches (default 10)')
    parser.add_argument('--preview-width', type=int, default=640, help='Preview image width in pixels (default 640)')


def start_from_args(args, incoming, outgoing, status, log=None):
    """Start the preview when --preview-port is set. Never raises: a preview problem must not stop tracking."""
    port = int(getattr(args, 'preview_port', 0) or 0)
    if port <= 0:
        return None
    try:
        preview = PreviewStream(incoming, outgoing, status, host=args.preview_host, port=port,
                                fps=args.preview_fps, width=args.preview_width, log=log).start()
    except (OSError, ValueError) as exc:
        message = f'Preview disabled ({exc}); tracking continues'
        if log is not None:
            log.warning(message)
        print(message, flush=True)
        return None
    message = f'Preview (read-only video): {preview.url}  status {preview.url}preview/status.json'
    if log is not None:
        log.info(message)
    print(message, flush=True)
    return preview
