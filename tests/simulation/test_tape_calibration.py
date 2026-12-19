"""Camera extrinsics from the floor tape square only, no floor tiles (2026-12-06, tag tapecal)."""
import math

import cv2
import numpy as np
import pytest

from swarm_v4.simulation.rgbd_camera import CameraPose, Intrinsics, RGBDCameraSim
from swarm_v4.state_layer import rgbd_perception as P

LENS = (-0.12, 0.05, 0.001, -0.001, 0.0)          # v4_rgbd_camera_node default lens_dist


def _sim(height, xy=(0.02, -0.03), tilt=(0.004, -0.003, 0.0)):
    intr = Intrinsics.from_hfov(720, 1232, 58.0, LENS)             # fov87 camera: 58 deg along x, 87 along y
    pose = CameraPose(np.array([xy[0], xy[1], height]), np.array(tilt))
    return RGBDCameraSim(intr, pose), intr, pose


def test_tape_scene_is_four_strips_on_the_arena_edge():
    sc = P.tape_square_scene(1.5, 1.5, 0.05)
    assert sorted(q.name for q in sc.quads) == ['tape_east', 'tape_north', 'tape_south', 'tape_west']
    for q in sc.quads:
        assert q.texture is None and q.colour == P.TAPE_COLOUR and q.center[2] == pytest.approx(0.001)
    n = next(q for q in sc.quads if q.name == 'tape_north')
    e = next(q for q in sc.quads if q.name == 'tape_east')
    assert n.center[1] == pytest.approx(1.5) and n.half_x == pytest.approx(1.525) and n.half_y == pytest.approx(0.025)
    assert e.center[0] == pytest.approx(1.5) and e.half_x == pytest.approx(0.025) and e.half_y == pytest.approx(1.475)


@pytest.mark.parametrize('height,half', [(3.05, 1.5), (5.55, 2.25)])
def test_tape_pose_matches_the_true_camera(height, half):
    sim, intr, pose = _sim(height)
    est = P.calibrate_extrinsics_tape(sim, intr, half, half, seed=1)
    pos_err = np.linalg.norm(est.C - pose.C)
    rot_err = math.degrees(float(np.linalg.norm(cv2.Rodrigues(est.R_cw @ pose.R_cw.T)[0])))
    assert pos_err < 0.012 and rot_err < 0.15                     # tiles with the same lens: 2-3 mm / 0.02-0.03 deg
    assert est.diag['method'] == 'tape' and est.diag['rms_reproj_px'] < 1.5
    assert est.diag['nominal_offset_deg'] < 5.0                   # the 90-deg symmetry resolved to the nadir mount


def test_tape_out_of_view_is_refused():
    sim, intr, _ = _sim(3.05)
    with pytest.raises(RuntimeError, match='tape'):
        P.calibrate_extrinsics_tape(sim, intr, 2.25, 2.25, seed=1)   # x edge beyond the 58-deg view at 3.05 m


def test_no_floor_tiles_in_the_tape_scene():
    sim, _, _ = _sim(3.05)
    bgr, _ = sim.render(P.tape_square_scene(1.5, 1.5), seed=0)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    _, ids, _ = det.detectMarkers(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
    assert ids is None
