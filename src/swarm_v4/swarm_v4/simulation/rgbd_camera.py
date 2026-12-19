"""Standalone RGB-D camera simulator (no ROS, no Gazebo, no GPU).

WHAT IT DOES
  Renders a BGR image and a metric z-depth image by casting one ray per pixel into an explicit
  scene made of textured quads (marker plates, calibration boards, floor tags), flat discs (airframe
  footprint) and the floor plane. Depth is the ray-plane intersection distance along the optical axis.
  A z-buffer resolves occlusion, so a drone above another hides it in BOTH images. Lens distortion
  (Brown-Conrady k1,k2,p1,p2,k3) is applied by inverting the distortion once per pixel; the
  detector therefore sees genuinely distorted pixels.

WHAT IT IS NOT
  Not a photometric renderer: no lighting, shadows, specular, rolling shutter, ISP, lens flare,
  or motion blur beyond an optional Gaussian blur. The depth noise model is a PROVISIONAL
  structured-light/ToF-like model (sd = a + b*z^2, correlated per-frame bias, edge dropout, 1 mm
  quantisation). It has NOT been fitted to any real sensor. Treat perception results as
  algorithm-level checks, not hardware validation.

FRAMES AND UNITS
  World: ENU, metres, z up, floor at z = 0.
  Camera optical frame: x right, y down, z forward (OpenCV). The nominal camera looks straight down:
      Xc = diag(1,-1,-1) @ (Xw - C)  (then a small true tilt Rt may be applied).
  Pixel (u,v): u right, v down, origin at the top-left corner pixel centre.
  Depth: float32 metres along +z_c, NaN = invalid. Times: seconds on the simulator clock.

I/O CONTRACT
  RGBDCameraSim.render(scene, t) -> (bgr uint8 HxWx3, depth float32 HxW)   (ground-truth-free output)
  RGBDSensor.capture(scene_provider, t) enqueues a frame; RGBDSensor.poll(now) returns frames whose
  arrival time <= now, each an RGBDFrame with capture stamps and arrival stamp.
"""

from __future__ import annotations
from dataclasses import dataclass, field
from collections import deque
import math
import numpy as np
import cv2

PROVISIONAL_NOTE = (
    'PROVISIONAL RGB-D sensor model (not measured on any real device): '
    'depth sd=a+b*z^2, per-frame bias, edge dropout, 1 mm quantisation, 55 ms latency.'
)


@dataclass(frozen=True)
class Intrinsics:
    width: int = 1280
    height: int = 960
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    dist: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)  # k1,k2,p1,p2,k3

    # Build pinhole intrinsics from image size and horizontal field of view.
    @staticmethod
    def from_hfov(width=1280, height=960, hfov_deg=100.0, dist=(0.0, 0.0, 0.0, 0.0, 0.0)):
        f = width / (2 * math.tan(math.radians(hfov_deg) / 2))
        return Intrinsics(width, height, f, f, (width - 1) / 2, (height - 1) / 2, tuple(dist))

    @property
    def K(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    @property
    def D(self):
        return np.array(self.dist, float)


# Rodrigues: rotation vector -> 3x3 rotation matrix.
def rot_vec(rv):
    R, _ = cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))
    return R


NADIR = np.diag([1.0, -1.0, -1.0])


@dataclass
class CameraPose:
    """World->camera: Xc = R_cw @ (Xw - C). R_cw = Rt @ NADIR; Rt is a small mounting tilt."""

    C: np.ndarray
    tilt_rotvec: np.ndarray = field(default_factory=lambda: np.zeros(3))

    @property
    def R_cw(self):
        return rot_vec(self.tilt_rotvec) @ NADIR

    # Transform world points into the camera frame.
    def world_to_cam(self, Pw):
        return (np.asarray(Pw, float) - self.C) @ self.R_cw.T

    # Transform camera-frame points into the world frame.
    def cam_to_world(self, Pc):
        return np.asarray(Pc, float) @ self.R_cw + self.C


@dataclass
class Quad:
    """Planar rectangle with an optional square grey texture. Centre/normal in world frame."""

    center: np.ndarray
    R_body: np.ndarray  # columns: local x, local y, local z (plane normal)
    half_x: float
    half_y: float
    texture: np.ndarray | None = None
    colour: tuple = (200, 200, 200)
    name: str = ''


@dataclass
class Disc:
    center: np.ndarray
    normal: np.ndarray
    radius: float
    colour: tuple = (70, 60, 55)
    name: str = ''


@dataclass
class Scene:
    quads: list = field(default_factory=list)
    discs: list = field(default_factory=list)
    floor_colour: tuple = (150, 162, 140)
    # Speed-up (2026-12-05, simfast; opt-in): the first `static_count` quads never move (floor tags). A renderer given a
    # `static_cache` dict draws them once per `static_key` and reuses that layer (identical pixels: same z-test).
    static_count: int = 0
    static_key: str = ''


# ------------------------------------------------------------------ textures -----------------
def marker_plate_texture(dictionary, marker_id, cells_px=8):
    """ArUco 4x4 marker (6x6 cells incl. black border) with a 1-cell white quiet zone. 64x64 grey."""
    m = cv2.aruco.generateImageMarker(dictionary, int(marker_id), 6 * cells_px)
    out = np.full((8 * cells_px, 8 * cells_px), 255, np.uint8)
    out[cells_px : 7 * cells_px, cells_px : 7 * cells_px] = m
    return out


# Greyscale chessboard image used for lens calibration views.
def chessboard_texture(cols, rows, px=24):
    """cols x rows SQUARES. Returns grey image ((rows)*px, cols*px) with a white border cell all round."""
    img = np.full(((rows + 2) * px, (cols + 2) * px), 255, np.uint8)
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[(r + 1) * px : (r + 2) * px, (c + 1) * px : (c + 2) * px] = 0
    return img


class RGBDCameraSim:
    """Ray-cast RGB-D renderer. Ground truth enters ONLY through the Scene argument."""

    # Precompute per-pixel rays (with lens distortion) and the empty-floor depth map.
    def __init__(self, intr: Intrinsics, pose: CameraPose, rgb_noise_sd=1.5, blur_sigma_px=0.0):
        self.intr = intr
        self.pose = pose
        self.rgb_noise_sd = rgb_noise_sd
        self.blur_sigma_px = blur_sigma_px
        W, H = intr.width, intr.height
        uu, vv = np.meshgrid(np.arange(W, dtype=np.float32), np.arange(H, dtype=np.float32))
        pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2).astype(np.float64)
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 20, 1e-9)
        try:
            und = cv2.undistortPoints(pts, intr.K, intr.D, criteria=crit)
        except cv2.error:  # OpenCV < 4.7 (ROS 2 Jazzy apt): same solver, older entry point
            und = cv2.undistortPointsIter(pts, intr.K, intr.D, None, None, crit)
        self.rays = und.reshape(H, W, 2).astype(np.float32)  # normalised (x/z, y/z), true lens
        # Floor plane z=0 in camera frame: n_w=(0,0,1) -> camera; point (0,0,0)
        self._floor_depth = self._plane_depth(np.array([0.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), None)
        self._rng_tex = np.random.default_rng(12345)
        self._floor_texture = (self._rng_tex.normal(0, 2.0, (H, W))).astype(np.float32)

    # ----------------------------------------------------------------- geometry helpers
    def _plane_depth(self, p0_w, n_w, roi):
        p0 = self.pose.world_to_cam(p0_w)
        n = self.pose.R_cw @ np.asarray(n_w, float)
        r = self.rays if roi is None else self.rays[roi]
        denom = n[0] * r[..., 0] + n[1] * r[..., 1] + n[2]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (n @ p0) / denom
        t = np.where((denom != 0) & (t > 0), t, np.inf)
        return t.astype(np.float32)

    # True world->pixel projection including distortion (evaluation only).
    def project(self, Pw):
        """True projection incl. distortion (used for ROI bounds and evaluation only)."""
        Pc = self.pose.world_to_cam(np.atleast_2d(Pw))
        if np.any(Pc[:, 2] <= 1e-3):
            raise ValueError('behind camera')
        uv, _ = cv2.projectPoints(Pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.intr.K, self.intr.D)
        return uv.reshape(-1, 2)

    def _roi(self, Pw, pad=3):
        try:
            uv = self.project(Pw)
        except ValueError:
            return None
        W, H = self.intr.width, self.intr.height
        x0 = int(max(0, math.floor(uv[:, 0].min()) - pad))
        x1 = int(min(W, math.ceil(uv[:, 0].max()) + pad + 1))
        y0 = int(max(0, math.floor(uv[:, 1].min()) - pad))
        y1 = int(min(H, math.ceil(uv[:, 1].max()) + pad + 1))
        if x1 <= x0 or y1 <= y0:
            return None
        return (slice(y0, y1), slice(x0, x1))

    # ----------------------------------------------------------------- render -----------------
    def render(self, scene: Scene, seed=0, static_cache=None, noise_pool=None):
        """static_cache (dict, optional): reuse the drawn static layer (see Scene.static_count). noise_pool (1-D float32
        standard-normal array, optional): RGB noise is a random slice of it instead of a fresh draw (same distribution)."""
        H, W = self.intr.height, self.intr.width
        n_static = int(getattr(scene, 'static_count', 0) or 0)
        key = (getattr(scene, 'static_key', ''), n_static, H, W, self.intr.cy)
        cached = static_cache.get(key) if (static_cache is not None and n_static) else None
        if cached is not None:
            rgb, depth = cached[0].copy(), cached[1].copy()
            quads = scene.quads[n_static:]
        else:
            depth = self._floor_depth.copy()
            rgb = np.empty((H, W, 3), np.float32)
            rgb[...] = np.array(scene.floor_colour, np.float32)
            rgb += self._floor_texture[..., None]
            quads = scene.quads
            if static_cache is not None and n_static:
                self._draw(Scene(scene.quads[:n_static], [], scene.floor_colour), rgb, depth, scene.quads[:n_static], [])
                static_cache[key] = (rgb.copy(), depth.copy())
                quads = scene.quads[n_static:]
        self._draw(scene, rgb, depth, quads, scene.discs)
        if self.blur_sigma_px > 0:
            rgb = cv2.GaussianBlur(rgb, (0, 0), self.blur_sigma_px)
        rng = np.random.default_rng(seed)
        if self.rgb_noise_sd > 0:
            if noise_pool is not None and noise_pool.size >= H * W:
                o = int(rng.integers(0, noise_pool.size - H * W + 1))
                rgb += noise_pool[o:o + H * W].reshape(H, W, 1) * np.float32(self.rgb_noise_sd)
            else:
                rgb += rng.standard_normal((H, W, 1), dtype=np.float32) * np.float32(
                    self.rgb_noise_sd
                )  # luminance noise, shared by channels
        bgr = np.clip(rgb, 0, 255).astype(np.uint8)
        depth[~np.isfinite(depth)] = np.nan
        return bgr, depth

    def _draw(self, scene, rgb, depth, quads, discs):
        """Z-tested drawing of quads and discs into rgb / depth (in place)."""
        drawables = []
        for q in quads:
            corners = (
                q.center
                + np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float)
                @ np.diag([q.half_x, q.half_y])
                @ q.R_body[:, :2].T
            )
            drawables.append((self.pose.world_to_cam(q.center)[2], 'q', q, corners))
        for d in discs:
            n = np.asarray(d.normal, float)
            n /= np.linalg.norm(n)
            e1 = np.cross(n, [1, 0, 0])
            e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-6 else np.array([0, 1.0, 0])
            e2 = np.cross(n, e1)
            ang = np.linspace(0, 2 * math.pi, 12, endpoint=False)
            corners = d.center + d.radius * (np.outer(np.cos(ang), e1) + np.outer(np.sin(ang), e2))
            drawables.append((self.pose.world_to_cam(d.center)[2], 'd', d, corners))
        for _, kind, obj, corners in drawables:
            roi = self._roi(corners)
            if roi is None:
                continue
            r = self.rays[roi]
            if kind == 'q':
                p0_w = obj.center
                n_w = obj.R_body[:, 2]
            else:
                p0_w = obj.center
                n_w = np.asarray(obj.normal, float) / np.linalg.norm(obj.normal)
            p0 = self.pose.world_to_cam(p0_w)
            n = self.pose.R_cw @ n_w
            denom = n[0] * r[..., 0] + n[1] * r[..., 1] + n[2]
            with np.errstate(divide='ignore', invalid='ignore'):
                t = (n @ p0) / denom
            valid = (np.abs(denom) > 1e-9) & (t > 0)
            Pc = np.stack([t * r[..., 0], t * r[..., 1], t], -1)
            delta = Pc - p0
            if kind == 'q':
                ex = self.pose.R_cw @ obj.R_body[:, 0]
                ey = self.pose.R_cw @ obj.R_body[:, 1]
                a = delta @ ex
                b = delta @ ey
                inside = valid & (np.abs(a) <= obj.half_x) & (np.abs(b) <= obj.half_y)
            else:
                inside = valid & (np.einsum('...i,...i', delta, delta) <= obj.radius**2)
            closer = inside & (t < depth[roi])
            if not closer.any():
                continue
            if kind == 'q' and obj.texture is not None:
                S = obj.texture.shape[0]
                Sx = obj.texture.shape[1]
                mapx = ((a + obj.half_x) / (2 * obj.half_x) * (Sx - 1)).astype(np.float32)
                mapy = ((obj.half_y - b) / (2 * obj.half_y) * (S - 1)).astype(np.float32)
                tex = cv2.remap(
                    obj.texture, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=255
                )
                col = np.repeat(tex[..., None].astype(np.float32), 3, 2)
            else:
                col = np.broadcast_to(np.array(obj.colour, np.float32), r.shape[:2] + (3,))
            sub = rgb[roi]
            sub[closer] = col[closer]
            dsub = depth[roi]
            dsub[closer] = t[closer].astype(np.float32)


# ------------------------------------------------------------------ sensor wrapper -----------
@dataclass
class DepthNoiseModel:
    """PROVISIONAL. sd(z)=a+b z^2 per pixel; plus a per-frame common bias sd; dropout at edges."""

    a_m: float = 0.005
    b_per_m: float = 0.002
    frame_bias_sd_m: float = 0.003
    quant_m: float = 0.001
    edge_range_m: float = 0.08
    random_dropout: float = 0.002
    max_range_m: float = 8.0
    min_range_m: float = 0.3
    systematic_bias_m: float = 0.0  # injectable calibration error (fault / mismatch)
    systematic_scale: float = 1.0

    # Add range limits, edge dropout, depth-dependent noise, frame bias and quantisation to a clean depth map.
    def apply(self, depth, rng, noise_pool=None):
        """noise_pool (optional 1-D float32 standard normals): per-pixel noise is a random slice of it and the random
        dropout picks Binomial(n, p) random pixels (same distributions, ~5x faster; 2026-12-05 simfast)."""
        d = depth.astype(np.float32).copy()
        valid = np.isfinite(d) & (d >= self.min_range_m) & (d <= self.max_range_m)
        d[~valid] = np.nan
        # edge flying-pixel / occlusion-boundary dropout (depth range over 3x3 neighbourhood)
        dd = np.where(np.isfinite(d), d, 0).astype(np.float32)
        k = np.ones((3, 3), np.uint8)
        rng_local = cv2.dilate(dd, k) - cv2.erode(dd, k)
        d[rng_local > self.edge_range_m] = np.nan
        sd = self.a_m + self.b_per_m * d**2
        d = d * self.systematic_scale + self.systematic_bias_m + float(rng.normal(0, self.frame_bias_sd_m))
        if noise_pool is not None and noise_pool.size >= d.size:
            o = int(rng.integers(0, noise_pool.size - d.size + 1))
            d = d + noise_pool[o:o + d.size].reshape(d.shape) * sd
            if self.random_dropout > 0:
                k = int(rng.binomial(d.size, self.random_dropout))
                d.reshape(-1)[rng.integers(0, d.size, k)] = np.nan
        else:
            d = d + (rng.standard_normal(d.shape).astype(np.float32) * sd)
            if self.random_dropout > 0:
                d[rng.random(d.shape) < self.random_dropout] = np.nan
        if self.quant_m > 0:
            d = np.round(d / self.quant_m) * self.quant_m
        return d.astype(np.float32)

    # Per-pixel depth standard deviation at range z.
    def sigma_z(self, z):
        return self.a_m + self.b_per_m * z * z


@dataclass
class RGBDFrame:
    seq: int
    t_capture_rgb: float
    t_capture_depth: float
    t_arrival: float
    bgr: np.ndarray
    depth_m: np.ndarray


@dataclass
class SensorTiming:
    latency_s: float = 0.055
    latency_jitter_s: float = 0.008
    period_s: float = 1 / 30
    depth_offset_s: float = 0.0  # depth exposure minus RGB exposure
    drop_probability: float = 0.0
    burst_dropout: tuple = ()  # ((t0,t1),...) windows with NO frames (fault injection)


class RGBDSensor:
    """Queue-based sensor. scene_provider(t)->Scene is called with the CAPTURE time of each channel."""

    def __init__(self, sim: RGBDCameraSim, noise: DepthNoiseModel = None, timing: SensorTiming = None, seed=0):
        self.sim = sim
        self.noise = noise or DepthNoiseModel()
        self.timing = timing or SensorTiming()
        self.rng = np.random.default_rng(seed)
        self.seq = 0
        self.queue = deque()
        self.next_t = None
        self.dropped = 0
        self.render_ms = []

    # True when the next frame should be captured.
    def due(self, now):
        if self.next_t is None:
            self.next_t = now
        return now + 1e-9 >= self.next_t

    # Render + degrade one RGB-D frame and queue it with its simulated latency (or drop it).
    def capture(self, scene_provider, now):
        import time as _t

        tm = self.timing
        self.next_t += tm.period_s
        if any(a <= now < b for a, b in tm.burst_dropout) or self.rng.random() < tm.drop_probability:
            self.dropped += 1
            return None
        t0 = _t.perf_counter()
        bgr, depth = self.sim.render(scene_provider(now), seed=int(self.rng.integers(1 << 31)))
        if abs(tm.depth_offset_s) > 1e-9:  # depth exposed at a different instant than RGB
            _, depth = self.sim.render(scene_provider(now + tm.depth_offset_s), seed=0)
        depth = self.noise.apply(depth, self.rng)
        self.render_ms.append((_t.perf_counter() - t0) * 1e3)
        lat = max(0.0, tm.latency_s + float(self.rng.normal(0, tm.latency_jitter_s)))
        self.seq += 1
        fr = RGBDFrame(self.seq, now, now + tm.depth_offset_s, now + lat, bgr, depth)
        self.queue.append(fr)
        return fr

    # Return frames whose arrival time has passed, in arrival order.
    def poll(self, now):
        out = []
        # frames may arrive out of order under jitter: deliver in arrival order
        ready = sorted([f for f in self.queue if f.t_arrival <= now + 1e-9], key=lambda f: f.t_arrival)
        for f in ready:
            self.queue.remove(f)
            out.append(f)
        return out
