"""Shared helpers for the v4 (standalone-Python v4) ROS 2 pipeline.

Topic contract added by the v4 pipeline (all JSON payloads are std_msgs/String):

  /camera/rgbd/color/image_raw      sensor_msgs/Image bgr8   header.stamp = CAPTURE time, published at ARRIVAL time
  /camera/rgbd/depth/image_raw      sensor_msgs/Image 32FC1  z-depth [m], NaN invalid, same stamp as colour
  /camera/rgbd/estimated_calibration  JSON (transient-local) ESTIMATED intrinsics/extrinsics/depth bias. Never the truth.
  /camera/rgbd/camera_info          sensor_msgs/CameraInfo with the ESTIMATED K/D (transient-local)
  /camera/rgbd/status               JSON 1 Hz: calibrated, frames, dropped, render ms
  /camera/rgbd/overlay              sensor_msgs/Image bgr8, detection overlay (reduced rate, for rqt_image_view)
  /swarm/perception/detections      JSON per processed frame: {seq,t_capture,t_arrival,detections:[{drone_id,
                                    marker_id,position,sigma,quality,n_depth_px}]}
  /swarm/perception/status          JSON 1 Hz: ready, frames, detections, rejected, mean ms
  /swarm/<id>/camera_pose           PoseWithCovarianceStamped (unchanged legacy contract, also produced by perception)
  /swarm/<id>/telemetry             JSON 50 Hz from the plant: roll/pitch/yaw (MSP_ATTITUDE-like), armed, link_ok
  /swarm/arm_cmd                    JSON {"drones":{"D1":true,...},"source":..}  executive arms, supervisor disarms
  /swarm/mission_trajectory         MultiDOFJointTrajectory  executive -> supervisor (same layout as desired_trajectory)
  /swarm/mission_status             JSON executive phase machine (phase, mission_t0, events, task)
  /swarm/supervisor_request         JSON executive -> supervisor {"cmd":"hold"|"land"|"release","reason":..,"drones":..}
  /swarm/supervisor_status          JSON supervisor 50 Hz: swarm_mode, drone_mode, resume_ok, disarmed, faults
  /swarm/desired_trajectory         supervisor -> controller (gated: HOLD / LAND overrides substituted)
  /swarm/formation_status           supervisor -> controller: {"status": <controller phase>} (TAKEOFF/SETTLE/ACQUIRE/
                                    RECOVERY/WAVE/COMPLETE/HOLD/LAND, or an inactive phase)
"""
from __future__ import annotations
import json
import math
from types import SimpleNamespace

import numpy as np

# Values copied from swarm_v4.mission/executive.py so the ROS pipeline reproduces the v4 mission.
FLOOR_TAGS = [(-2.6, -2.2), (2.6, -2.2), (-2.6, 2.2), (2.6, 2.2), (0.0, -2.7), (0.0, 2.7), (-2.7, 0.0), (2.7, 0.0)]
FLOOR_TAGS_CAMERA_HEIGHT_M = 5.01     # camera height FLOOR_TAGS were laid out for (scaled with the camera, tag scale)
FLOOR_TAGS_HFOV_DEG = 100.0           # ... and the camera they were laid out for: 100 deg along x, 4:3 image (1280 x 960)
FLOOR_TAGS_ASPECT = 0.75
FLIGHT_PHASES = ('TAKEOFF', 'SETTLE', 'PLAN', 'ACQUIRE', 'RECOVERY', 'WAVE', 'COMPLETE', 'HOLD', 'LAND')


def sim_floor_tags(camera_height_m: float, hfov_deg: float = FLOOR_TAGS_HFOV_DEG,
                   aspect: float = FLOOR_TAGS_ASPECT) -> list[tuple[float, float]]:
    """FLOOR_TAGS moved so the camera sees them at the SAME image positions as the original layout (5.01 m, 100 deg,
    4:3), for any height, field of view along x (hfov_deg) and image height/width (aspect). x and y scale separately
    (fov87: a 58 x 87 deg portrait camera would otherwise cut the x = +-2.7 tags at the image edge). With the original
    camera this is the old height-only scaling (tag scale)."""
    t0 = math.tan(math.radians(FLOOR_TAGS_HFOV_DEG) / 2.0)
    t = math.tan(math.radians(hfov_deg) / 2.0)
    kx = camera_height_m * t / (FLOOR_TAGS_CAMERA_HEIGHT_M * t0)
    ky = camera_height_m * t * aspect / (FLOOR_TAGS_CAMERA_HEIGHT_M * t0 * FLOOR_TAGS_ASPECT)
    return [(x * kx, y * ky) for x, y in FLOOR_TAGS]


def euler_to_quat(roll, pitch, yaw):
    """ZYX (yaw-pitch-roll) Euler -> quaternion (w, x, y, z); matches rigid_body.rotation()."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def quat_to_euler(w, x, y, z):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def parse_faults(text):
    """faults_json launch parameter -> list of v4 fault dicts (times in seconds after mission start)."""
    if not text or not str(text).strip():
        return []
    data = json.loads(text)
    if isinstance(data, dict):
        data = [data]
    if not isinstance(data, list) or not all(isinstance(f, dict) and 'kind' in f for f in data):
        raise ValueError('faults_json must be a JSON list of {"kind": ..., ...} objects')
    return [dict(f) for f in data]


def parse_starts(text, n):
    """'' -> None (random seeded layout); else JSON [[x,y],...] with n entries."""
    if not text or not str(text).strip():
        return None
    pts = json.loads(text)
    if len(pts) != n:
        raise ValueError(f'starts_json must list {n} [x,y] positions')
    return [(float(p[0]), float(p[1])) for p in pts]


def start_layout(ids, seed, starts=None, min_sep=0.84, bounds=(-2.15, 2.15, -2.15, 2.15)):
    """Same ground layout as swarm_v4.mission.executive.Mission for the same (n, seed, params file).
    bounds = (x0, x1, y0, y1), see params.spawn_bounds()."""
    from swarm_v4.simulation.ground_vision_audit import scattered_starts
    n = len(ids)
    if starts is not None:
        return {f'D{k+1}': np.array([float(p[0]), float(p[1]), 0.0]) for k, p in enumerate(starts)}
    return scattered_starts(n, seed, min_separation_m=min_sep, xy_bounds=tuple(bounds))


class FusedLite:
    """FusedState-shaped view built from /estimated_state + /estimator_health (what the executive and the
    supervisor are allowed to see; never truth)."""
    __slots__ = ('drone_id', 'position', 'velocity', 'pos_sigma', 'vel_sigma', 'status', 'raw', 'receive_t')

    def __init__(self, drone_id, position, velocity, pos_sigma, vel_sigma, status, control_time, receive_t):
        self.drone_id = drone_id
        self.position = np.asarray(position, float)
        self.velocity = np.asarray(velocity, float)
        self.pos_sigma = np.asarray(pos_sigma, float)
        self.vel_sigma = np.asarray(vel_sigma, float)
        self.status = status
        self.raw = SimpleNamespace(control_time=float(control_time))
        self.receive_t = receive_t


class EstimateCache:
    """Joins Odometry and health JSON per drone into FusedLite objects."""

    def __init__(self, ids):
        self.ids = list(ids)
        self.odom = {}
        self.health = {}

    def on_odom(self, d, m, now):
        if m.header.frame_id != 'map':
            return
        p = m.pose.pose.position
        v = m.twist.twist.linear
        ps = [math.sqrt(max(0.0, m.pose.covariance[i])) for i in (0, 7, 14)]
        vs = [math.sqrt(max(0.0, m.twist.covariance[i])) for i in (0, 7, 14)]
        st = m.header.stamp
        self.odom[d] = ((p.x, p.y, p.z), (v.x, v.y, v.z), ps, vs, st.sec + 1e-9 * st.nanosec, now)

    def on_health(self, d, m):
        try:
            h = json.loads(m.data)
        except ValueError:
            return
        if isinstance(h, dict) and h.get('drone_id', d) == d:
            self.health[d] = h

    def get(self, d):
        o = self.odom.get(d)
        if o is None:
            return None
        status = str(self.health.get(d, {}).get('status', 'LOST'))
        return FusedLite(d, o[0], o[1], o[2], o[3], status, o[4], o[5])

    def all(self, max_age_s=None, now=None):
        out = {}
        for d in self.ids:
            f = self.get(d)
            if f is None:
                return None
            if max_age_s is not None and now is not None and now - f.receive_t > max_age_s:
                return None
            out[d] = f
        return out


def make_traj_msg(ids, setpoints, stamp_s):
    """setpoints: {id: (p[3], v[3], a[3])} -> MultiDOFJointTrajectory, header.stamp = execution time."""
    from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint
    from geometry_msgs.msg import Transform, Twist
    from .ros_helpers import to_stamp
    msg = MultiDOFJointTrajectory()
    msg.header.frame_id = 'map'
    msg.header.stamp = to_stamp(stamp_s)
    msg.joint_names = list(ids)
    pt = MultiDOFJointTrajectoryPoint()
    for d in ids:
        p, v, a = setpoints[d]
        tr = Transform()
        tr.translation.x, tr.translation.y, tr.translation.z = (float(x) for x in p)
        tr.rotation.w = 1.0
        tv = Twist()
        tv.linear.x, tv.linear.y, tv.linear.z = (float(x) for x in v)
        ta = Twist()
        ta.linear.x, ta.linear.y, ta.linear.z = (float(x) for x in a)
        pt.transforms.append(tr)
        pt.velocities.append(tv)
        pt.accelerations.append(ta)
    msg.points.append(pt)
    return msg


def read_traj_msg(m):
    """MultiDOFJointTrajectory -> (stamp_s, {id: (p, v, a)}) or None."""
    if m.header.frame_id != 'map' or not m.points:
        return None
    pt = m.points[0]
    if not (len(pt.transforms) == len(pt.velocities) == len(pt.accelerations) == len(m.joint_names)):
        return None
    t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec + pt.time_from_start.sec + 1e-9 * pt.time_from_start.nanosec
    out = {}
    for i, d in enumerate(m.joint_names):
        tr = pt.transforms[i].translation
        v = pt.velocities[i].linear
        a = pt.accelerations[i].linear
        out[d] = (np.array([tr.x, tr.y, tr.z]), np.array([v.x, v.y, v.z]), np.array([a.x, a.y, a.z]))
    return t, out


def json_msg(obj):
    from std_msgs.msg import String
    m = String()
    m.data = json.dumps(obj, default=_json_default)
    return m


def _json_default(o):
    if hasattr(o, 'tolist'):
        return o.tolist()
    if isinstance(o, (set, frozenset)):
        return sorted(o)
    return str(o)


def latched_qos(depth=1):
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
    return QoSProfile(depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                      reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)


def image_msg(arr, stamp_s, frame_id, encoding):
    """numpy -> sensor_msgs/Image without cv_bridge (keeps the node free of the cv_bridge/OpenCV ABI pairing)."""
    from sensor_msgs.msg import Image
    from .ros_helpers import to_stamp
    a = np.ascontiguousarray(arr)
    m = Image()
    m.header.stamp = to_stamp(stamp_s)
    m.header.frame_id = frame_id
    m.height, m.width = int(a.shape[0]), int(a.shape[1])
    m.encoding = encoding
    m.is_bigendian = 0
    m.step = int(a.strides[0])
    m.data = a.tobytes()
    return m


def image_array(m):
    if m.encoding == 'bgr8':
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    if m.encoding == '32FC1':
        return np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
    if m.encoding == 'mono8':
        return np.frombuffer(m.data, np.uint8).reshape(m.height, m.width)
    raise ValueError(f'unsupported encoding {m.encoding}')
