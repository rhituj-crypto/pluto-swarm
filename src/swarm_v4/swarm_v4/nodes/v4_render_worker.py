"""Process-pool worker for the RGB-D renderer (one full RGBDCameraSim per worker process).

The v4 ray-cast renderer costs ~60-100 ms per 1280x960 frame on one core, far more than the ~55 ms sensor latency
it is supposed to model. The ROS camera node therefore splits every frame into horizontal BANDS rendered in
parallel. A band is rendered by the UNCHANGED `RGBDCameraSim.render()` on a *view* of the full camera whose ray
table / floor tables are row slices and whose principal point is shifted by the band offset (cy' = cy - r0), so
every pixel's ray, z-buffer and texture lookup is exactly the full-frame one.

Noise: RGB luminance noise and per-pixel depth noise are drawn per band from independent seeds (same distribution
as v4, different realisation). The per-frame depth bias is drawn ONCE per frame by the caller and passed in as part
of `systematic_bias_m` (frame_bias_sd_m = 0 here). Depth edge dropout uses a 3x3 neighbourhood, so each band is
rendered with a 1-row halo that is cropped after DepthNoiseModel.apply().
"""
from dataclasses import replace

import numpy as np

_SIM = None
_STATIC = {}          # static floor layer per band (Scene.static_count / static_key), simfast
_POOL = None          # standard-normal pool for RGB / depth noise, simfast


def init_worker(intr_kwargs, C, tilt_rotvec, cv_threads=1):
    global _SIM
    import cv2
    cv2.setNumThreads(int(cv_threads))     # N workers x all-core OpenCV threads would oversubscribe the CPU
    from swarm_v4.simulation.rgbd_camera import Intrinsics, CameraPose, RGBDCameraSim
    _SIM = RGBDCameraSim(Intrinsics(**intr_kwargs), CameraPose(np.asarray(C, float), np.asarray(tilt_rotvec, float)))
    global _POOL
    n = int(_SIM.intr.width * _SIM.intr.height * 1.5)
    _POOL = np.random.default_rng(int.from_bytes(__import__('os').urandom(4), 'little')).standard_normal(n, dtype=np.float32)


def ping():
    return _SIM is not None


def _band_view(r0, r1):
    from swarm_v4.simulation.rgbd_camera import RGBDCameraSim
    s = _SIM
    v = object.__new__(RGBDCameraSim)
    v.intr = replace(s.intr, height=r1 - r0, cy=s.intr.cy - r0)
    v.pose = s.pose
    v.rgb_noise_sd = s.rgb_noise_sd
    v.blur_sigma_px = s.blur_sigma_px
    v.rays = s.rays[r0:r1]
    v._floor_depth = s._floor_depth[r0:r1]
    v._floor_texture = s._floor_texture[r0:r1]
    v._rng_tex = None
    return v


def render_band(scene, r0, r1, render_seed, noise_kwargs, noise_seed):
    """Rows [r0, r1) of the frame -> (bgr, depth_with_noise, ms)."""
    from swarm_v4.simulation.rgbd_camera import DepthNoiseModel
    import time
    t0 = time.perf_counter()
    H = _SIM.intr.height
    a, b = max(0, r0 - 1), min(H, r1 + 1)          # 1-row halo for the 3x3 edge-dropout neighbourhood
    bgr, depth = _band_view(a, b).render(scene, seed=int(render_seed), static_cache=_STATIC.setdefault((a, b), {}),
                                         noise_pool=_POOL)
    depth = DepthNoiseModel(**noise_kwargs).apply(depth, np.random.default_rng(int(noise_seed)), noise_pool=_POOL)
    return bgr[r0 - a:r1 - a], depth[r0 - a:r1 - a], (time.perf_counter() - t0) * 1e3


def render(scene, render_seed, noise_kwargs, noise_seed):
    """Whole frame in one call (equivalent to RGBDSensor.capture)."""
    return render_band(scene, 0, _SIM.intr.height, render_seed, noise_kwargs, noise_seed)
