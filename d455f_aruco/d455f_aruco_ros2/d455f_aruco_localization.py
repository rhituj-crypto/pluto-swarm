#!/usr/bin/env python3
"""Four-marker localization with calibrated mounting geometry and optional ROS 2."""
from dataclasses import dataclass, replace
import math
import sys

import cv2
import numpy as np

import d455f_aruco_swarm as tracker
from swarm_world import MotionTrack, RawTrack


NO_DEPTH = (None, None, 'no usable depth inside marker', None, None)
UNSYNC_DEPTH = (None, None, 'unsynchronized RGB/depth', None, None)


def rotation_rpy(angles):
    """Body to marker for Rz(yaw) @ Ry(pitch) @ Rx(roll), in degrees."""
    roll, pitch, yaw = np.radians(angles)
    cr, cp, cy = np.cos([roll, pitch, yaw])
    sr, sp, sy = np.sin([roll, pitch, yaw])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def attitude(rotation):
    """Return XYZ/W quaternion, fixed-axis RPY in degrees, and Euler singularity."""
    vector = cv2.Rodrigues(rotation)[0].ravel()
    angle = float(np.linalg.norm(vector))
    scale = math.sin(angle/2)/angle if angle > 1e-8 else .5
    quaternion = np.r_[vector*scale, math.cos(angle/2)]
    horizontal = math.hypot(rotation[0,0],rotation[1,0])
    singular = horizontal < 1e-6
    pitch = math.atan2(-rotation[2,0],horizontal)
    if singular:
        roll = 0.
        yaw = math.atan2(-rotation[0,1],rotation[1,1])
    else:
        roll = math.atan2(rotation[2,1],rotation[2,2])
        yaw = math.atan2(rotation[1,0],rotation[0,0])
    return quaternion, (np.degrees([roll,pitch,yaw])+180.) % 360.-180., singular


def rotation_distance(a, b):
    cosine = (float(np.sum(a*b))-1.)/2.
    return math.degrees(math.acos(max(-1.,min(1.,cosine))))


def skew(vector):
    x, y, z = vector
    return np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])


def rotation_jacobian(vector):
    """Map Rodrigues parameter perturbations to fixed-axis rotation perturbations."""
    angle = float(np.linalg.norm(vector))
    cross = skew(vector)
    if angle < 1e-5:
        return np.eye(3)+.5*cross+cross@cross/6.
    return (np.eye(3) + (1.-math.cos(angle))/angle**2*cross
            + (angle-math.sin(angle))/angle**3*(cross@cross))


@dataclass(frozen=True)
class Mount:
    body_to_marker: np.ndarray
    marker_to_center_body_m: np.ndarray


def camera_geometry(marker, mount, legacy_offset):
    if mount is None:
        return marker.rotation @ legacy_offset, None
    camera_from_body = marker.rotation @ mount.body_to_marker
    return camera_from_body @ mount.marker_to_center_body_m, camera_from_body


def world_geometry(marker, floor, camera_offset, camera_from_body):
    """Transform the measured marker point once, then apply its rotated lever arm."""
    world_from_camera = floor.rotation.T
    marker_world = floor.world(marker.translation)
    center_world = marker_world + world_from_camera @ camera_offset
    world_from_body = None if camera_from_body is None else world_from_camera @ camera_from_body
    return marker_world, center_world, world_from_body


def camera_measurement_covariance(marker, confirmed, delta):
    """Approximate fixed-axis [position, rotation] covariance at the RGB marker."""
    depth_sigma = .015 + delta/2 if confirmed else .05
    lateral_sigma = max(.003,.35*depth_sigma)

    # Pixel Jacobian comes from the same IPPE reprojection already used to score the pose.
    parameter_covariance = np.zeros((6,6))
    if marker.jacobian is not None:
        _, singular, vectors = np.linalg.svd(marker.jacobian, full_matrices=False)
        pixel_sigma = max(.35, marker.error)
        # Bound numerical inversion near a singular view. Ambiguous orientations
        # are separately marked unavailable rather than inferred from this prior.
        singular = np.maximum(singular, max(1e-5, singular[0]*1e-6))
        parameter_covariance = (vectors.T * (pixel_sigma/singular)**2) @ vectors

    rotation_map = (rotation_jacobian(marker.rotation_vector) if marker.rotation_vector is not None
                    else np.eye(3))
    transform = np.zeros((6,6))
    transform[:3,3:] = np.eye(3)
    transform[3:,:3] = rotation_map
    covariance = transform @ parameter_covariance @ transform.T
    # Include the depth reliability prior alongside reprojection uncertainty.
    covariance[:3,:3] += np.diag([lateral_sigma**2,lateral_sigma**2,depth_sigma**2])
    covariance[3:,3:] += np.eye(3)*math.radians(.5)**2
    return covariance


def measurement_covariance(marker, floor, plane, camera_offset, confirmed, delta, alternatives,
                           camera_covariance=None):
    """Rotate camera covariance and propagate the marker-to-centre lever arm."""
    world_from_camera = floor.rotation.T
    floor_rms = max(.001,plane['rms_m'])
    floor_span = max(.12,plane.get('span_m',.35))
    floor_angle = min(.20, floor_rms/floor_span)
    if camera_covariance is None:
        camera_covariance = camera_measurement_covariance(marker,confirmed,delta)
    transform = np.zeros((6,6))
    transform[:3,:3] = transform[3:,3:] = world_from_camera
    transform[:3,3:] = -world_from_camera @ skew(camera_offset)
    covariance = transform @ camera_covariance @ transform.T
    floor_lever = marker.translation + camera_offset - floor.translation
    floor_cross = skew(world_from_camera @ floor_lever)
    covariance[:3,:3] += np.eye(3)*floor_rms**2 + (floor_cross @ floor_cross.T)*floor_angle**2
    covariance[3:,3:] += np.eye(3)*floor_angle**2
    for change in alternatives:
        world_change = world_from_camera @ change
        covariance[:3,:3] += np.outer(world_change,world_change)/4.
    return (covariance+covariance.T)/2.


def diagonal_center(corners):
    """Projective centre of a square: the intersection of its image diagonals (not the corner mean)."""
    p0, p1, p2, p3 = (np.append(np.asarray(c, dtype=float), 1.) for c in corners)
    point = np.cross(np.cross(p0, p2), np.cross(p1, p3))
    if abs(point[2]) < 1e-9:
        return np.mean(np.asarray(corners, dtype=float), axis=0)
    return point[:2]/point[2]


def plane_points(rays, normal, offset):
    """Intersect camera rays (z = 1) with the plane normal . p = offset (camera frame)."""
    rays = np.atleast_2d(rays)
    return rays*(offset/(rays @ normal))[:, None]


def small_marker_geometry(corners_ideal, matrix, size, floor, samples, prior_height, args, size_scale=1.):
    """Level-marker range + centre ray: the pose of a 10-25 px tag is ambiguous, its centre and size are not.

    A drone flies within ~10 deg of level, so its top marker is taken parallel to the floor. Then
      * range from SIZE: the four corners back-projected onto a floor-parallel plane must be `size` apart; that fixes
        the plane height exactly (perspective and camera tilt included);
      * range from DEPTH: the stereo points the tracker already sampled inside the marker, as floor heights;
      * `size_scale` corrects the size range for corner shrink on a blurred tag / print error (learnt from depth:
        on the bench the 12 px tag read ~4 % small, which put every size-based pose BELOW the floor);
      * position = the projective centre ray cut at the fused height (independent of the IPPE branch);
      * yaw = direction of the marker's edges on that plane (unambiguous; only roll/pitch are ambiguous).
    Returns (dict, None) or (None, reason).
    """
    inverse = np.linalg.inv(matrix)
    corners = np.asarray(corners_ideal, dtype=float).reshape(4, 2)
    rays = (inverse @ np.c_[corners, np.ones(4)].T).T
    rays /= rays[:, 2:3]
    center_ray = inverse @ np.append(diagonal_center(corners), 1.)
    center_ray /= center_ray[2]
    normal = floor.rotation[:, 2]                     # world +z (up, toward the camera) in camera axes
    normal_offset = float(normal @ floor.translation)
    if not np.all(rays @ normal < 0):
        return None, 'small marker: ray does not meet the floor plane'
    unit = plane_points(rays, normal, -1.)            # corners on the floor-parallel plane at offset -1
    sides = np.linalg.norm(np.roll(unit, -1, axis=0)-unit, axis=1)
    diagonals = np.linalg.norm(unit[[2, 3]]-unit[[0, 1]], axis=1)/math.sqrt(2.)
    unit_size = float(np.mean(np.r_[sides, diagonals]))
    if not unit_size > 0:
        return None, 'small marker: degenerate corners'
    edge_px = float(np.mean(np.linalg.norm(np.roll(corners, -1, axis=0)-corners, axis=1)))
    if edge_px < 6 or np.ptp(sides)/unit_size > .45:
        return None, 'small marker: corners not a square (blur or wrong decode)'
    raw_size_offset = -size/unit_size                 # plane offset at which the corners are `size` apart
    size_offset = raw_size_offset*size_scale
    size_height = size_offset-normal_offset
    camera_range = abs(size_offset)
    size_sigma = camera_range*(args.small_marker_px_sigma/edge_px+args.small_marker_tilt_sigma)

    depth_height = depth_sigma = scale_sample = None
    all_heights = [float(normal @ point)-normal_offset for _, point, _ in samples]
    # The probes sit 6-10 px apart on the tag; on a small drone some see the floor or a prop through a gap.
    # Keep the largest group that agrees within 2.5 cm (ties: the higher group, the floor leaks in from below).
    depth_heights = []
    for value in all_heights:
        group = [h for h in all_heights if abs(h-value) <= .025]
        if (len(group), np.mean(group)) > (len(depth_heights), np.mean(depth_heights) if depth_heights else -1e9):
            depth_heights = group
    probes = len(depth_heights)
    if probes == 1 and len(all_heights) > 1:
        depth_heights, probes = [], 0              # two or more probes that all disagree: no depth this frame
    spread = None
    if depth_heights:
        spread = float(np.ptp(depth_heights)) if probes > 1 else 0.
        if spread <= args.small_marker_depth_spread:
            depth_height = float(np.median(depth_heights))
            depth_sigma = max(.012, args.small_marker_depth_rel_sigma*camera_range)+spread/2

    if depth_height is not None and probes >= 3 and spread <= .02:
        scale_sample = (depth_height+normal_offset)/raw_size_offset
    detail = 'size range (no depth in marker)'
    height, sigma, confirmed, delta = size_height, size_sigma, False, 0.
    if depth_height is not None:
        delta = abs(depth_height-size_height)
        if delta <= 3*math.hypot(depth_sigma, size_sigma):
            weight = size_sigma**2/(size_sigma**2+depth_sigma**2)
            height = weight*depth_height+(1-weight)*size_height
            sigma = 1/math.sqrt(1/size_sigma**2+1/depth_sigma**2)
            confirmed, detail = True, 'depth confirmed'
        else:
            # Disagreement: mixed floor/drone depth pixels or a blurred decode. Keep the branch that continues the
            # recent track; without one, trust depth only when several probes agree.
            use_depth = (abs(depth_height-prior_height) < abs(size_height-prior_height) if prior_height is not None
                         else probes >= 2)
            if use_depth:
                height, sigma, confirmed, detail = depth_height, depth_sigma+delta/4, True, 'depth confirmed'
            else:
                sigma, detail = size_sigma+delta/4, 'size range (depth disagrees)'
    if height < -args.small_marker_floor_margin:
        return None, 'pose below floor | check size and mount'
    if height < 0.:
        # A resting drone reads a few cm under the floor from range noise alone; it cannot be below it.
        sigma, height = max(sigma, -height), 0.
    if height > -normal_offset-.25:
        return None, 'small marker: height above the camera reach'

    offset = height+normal_offset
    marker_camera = plane_points(center_ray, normal, offset)[0]
    world_corners = np.array([floor.world(p) for p in plane_points(rays, normal, offset)])
    x_axis = (world_corners[1]-world_corners[0])+(world_corners[2]-world_corners[3])
    y_axis = (world_corners[0]-world_corners[3])+(world_corners[1]-world_corners[2])
    yaw_x = math.atan2(x_axis[1], x_axis[0])
    yaw_y = math.atan2(y_axis[1], y_axis[0])-math.pi/2
    yaw = math.atan2(math.sin(yaw_x)+math.sin(yaw_y), math.cos(yaw_x)+math.cos(yaw_y))
    c, s = math.cos(yaw), math.sin(yaw)
    world_marker_rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])

    # World covariance: a range error moves the point along its ray; pixel noise moves it across.
    along = floor.rotation.T @ (center_ray/(center_ray @ normal))
    lateral = args.small_marker_px_sigma/matrix[0, 0]*marker_camera[2]
    covariance = np.zeros((6, 6))
    covariance[:3, :3] = np.outer(along, along)*sigma**2+np.eye(3)*lateral**2
    tilt = math.radians(10.)
    yaw_sigma = max(math.radians(.5), args.small_marker_px_sigma*1.5/edge_px)
    covariance[3:, 3:] = np.diag([tilt**2, tilt**2, yaw_sigma**2])
    depth_points = {index: depth for index, _, depth in samples}
    corner_depths = [depth_points[i] for i in range(1, 5) if i in depth_points]
    return dict(height=height, sigma=sigma, confirmed=confirmed, marker_camera=marker_camera,
                marker_world=floor.world(marker_camera), world_marker_rotation=world_marker_rotation,
                camera_rotation=floor.rotation @ world_marker_rotation, covariance=covariance,
                depth=(float(marker_camera[2]), float(delta), detail, depth_points.get(0),
                       float(np.mean(corner_depths)) if len(corner_depths) == 4 else None),
                edge_px=edge_px, yaw=yaw, scale_sample=scale_sample), None


@dataclass
class Observation:
    depth: tuple = NO_DEPTH
    camera_point: np.ndarray | None = None
    marker_camera: np.ndarray | None = None
    marker_camera_rotation: np.ndarray | None = None
    marker_camera_covariance: np.ndarray | None = None
    marker_world: np.ndarray | None = None
    world_point: np.ndarray | None = None
    world_marker_rotation: np.ndarray | None = None
    body_rotation: np.ndarray | None = None
    covariance: np.ndarray | None = None
    noise: float | np.ndarray = .03
    error: float | None = None
    marker_height: float | None = None
    source: str | None = None
    reason: str | None = None
    quality: str = 'unavailable'
    candidates: int = 0
    size_scale: float | None = None


@dataclass
class LastAttitude:
    stamp: float
    marker_rotation: np.ndarray
    quaternion: np.ndarray | None = None
    covariance: np.ndarray | None = None
    yaw: float | None = None


class DroneLocalization:
    csv_fields = ('mount_configured','reference_point','predicted','marker_pose_valid','marker_position_camera_m',
                  'marker_quaternion_camera_xyzw','marker_pose_covariance_camera','marker_position_world_m',
                  'drone_center_height_m',
                  'orientation_valid','orientation_held','rpy_deg','yaw_unwrapped_deg','quaternion_xyzw',
                  'orientation_covariance_rad2','position_covariance_m2','velocity_covariance_m2_s2',
                  'pose_quality','pose_candidates','innovation_sq','filter_reset')

    def __init__(self, args, mounts):
        self.args = args
        self.mounts = mounts
        self.legacy_offset = np.asarray(args.marker_offset)
        self.last_attitudes = {}
        self.raw_covariances = {}
        self.last_heights = {}
        self.size_scales = {}

    def make_track(self):
        if self.args.output_mode == 'raw':
            return RawTrack()
        gate = self.args.kalman_gate if self.args.kalman_gate > 0 else None
        return MotionTrack(acceleration_std=self.args.kalman_acceleration_std, innovation_gate=gate)

    def make_comparison(self):
        from drone_pose_reports import DronePoseComparison
        return DronePoseComparison(self.args)

    def reset(self):
        self.last_attitudes.clear()
        self.raw_covariances.clear()
        self.last_heights.clear()

    def uses_small_marker(self, edge_px):
        return (getattr(self.args, 'small_marker', False) and edge_px is not None
                and edge_px <= self.args.small_marker_max_px)

    def observe_small(self, mid, now, corners_ideal, matrix, size, floor, plane, samples, synchronized):
        """--small-marker path: position and yaw without choosing between ambiguous IPPE branches."""
        result = Observation(candidates=0, quality='small-marker')
        if floor is None or plane is None:
            result.reason = 'floor frame unavailable'
            return result
        prior = self.last_heights.get(mid)
        prior_height = prior[1] if prior is not None and now-prior[0] <= .5 else None
        scale = self.size_scales.get(mid, (self.args.small_marker_size_scale, 0))
        geometry, reason = small_marker_geometry(corners_ideal, matrix, size, floor,
                                                 samples if synchronized else [], prior_height, self.args,
                                                 size_scale=scale[0])
        if geometry is None:
            result.reason = reason
            return result
        result.depth = geometry['depth']
        sample = geometry['scale_sample']
        if sample is not None and .8 <= sample <= 1.2:
            value, count = scale
            rate = max(.02, 1/(count+1))              # fast average over the first samples, then slow
            self.size_scales[mid] = scale = (value+rate*(sample-value), count+1)
        result.size_scale = scale[0]
        if self.args.require_depth and not geometry['confirmed']:
            result.reason = geometry['depth'][2]
            return result
        mount = self.mounts.get(mid)
        world_from_marker = geometry['world_marker_rotation']
        if mount is not None:
            world_from_body = world_from_marker @ mount.body_to_marker
            center = geometry['marker_world'] + world_from_body @ mount.marker_to_center_body_m
        else:
            world_from_body = None
            center = geometry['marker_world'] + world_from_marker @ self.legacy_offset
        result.error = 0.
        result.marker_camera = geometry['marker_camera']
        result.marker_camera_rotation = geometry['camera_rotation']
        result.camera_point = geometry['marker_camera']
        result.marker_world = geometry['marker_world']
        result.marker_height = float(geometry['marker_world'][2])
        result.world_point = center
        result.world_marker_rotation = world_from_marker
        result.body_rotation = world_from_body
        covariance = geometry['covariance'].copy()
        covariance[:3, :3] += np.eye(3)*max(.001, plane['rms_m'])**2
        result.covariance = covariance
        result.noise = (float(np.sqrt(np.max(np.diag(covariance)[:3]))) if self.args.output_mode == 'raw'
                        else covariance[:3, :3])
        result.source = 'RGB+depth' if geometry['confirmed'] else 'RGB size'
        self.last_heights[mid] = (now, geometry['height'])
        return result

    def choose_pose(self, mid, now, options, floor, samples, synchronized):
        results = [(pose, tracker.evaluate_marker_depth(samples,pose,self.args)
                    if synchronized else UNSYNC_DEPTH) for pose in options]
        confirmed = [item for item in results if item[1][2] == 'depth confirmed']
        pool = confirmed or results
        best_px = min(item[0].error for item in pool)
        close = [item for item in pool if item[0].error <= best_px+self.args.ambiguity_px]
        if confirmed:
            best_delta = min(item[1][1] for item in close)
            close = [item for item in close if item[1][1] <= best_delta+.015]
        choice = min(close,key=lambda item:item[0].error)
        if len(close) == 1:
            depth_resolved = bool(confirmed) and (len(confirmed) < len(options) or
                sum(o.error <= best_px+self.args.ambiguity_px for o,_ in pool) > 1)
            quality = ('single' if len(options) == 1 else
                       'depth-resolved' if depth_resolved else 'reprojection-resolved')
            return choice, quality, []
        if all(rotation_distance(choice[0].rotation,item[0].rotation) < 10. for item in close):
            return choice, 'similar-candidates', [item[0] for item in close if item is not choice]

        prior = self.last_attitudes.get(mid)
        if floor is not None and prior is not None and 0 <= now-prior.stamp <= self.args.prediction_seconds:
            world_from_camera = floor.rotation.T
            ranked = sorted((rotation_distance(prior.marker_rotation,world_from_camera @ item[0].rotation),i)
                            for i,item in enumerate(close))
            angle,index = ranked[0]
            plausible = 12. + self.args.attitude_rate_deg_s*(now-prior.stamp)
            if angle <= plausible and ranked[1][0]-angle >= 8.:
                return close[index], 'continuity-resolved', []
        return choice, 'ambiguous', [item[0] for item in close if item is not choice]

    def observe(self, mid, now, candidates, floor, plane, samples, synchronized, *, edge_px=None):
        result = Observation(candidates=len(candidates))
        options = [candidate for candidate in candidates if .15 <= candidate.translation[2] <= self.args.max_range]
        if not options:
            result.reason = 'marker pose out of camera range | check size'
            return result
        (marker, result.depth), result.quality, alternatives = self.choose_pose(
            mid,now,options,floor,samples,synchronized)
        # On a small tag, a one-pixel edge error can bias axial PnP depth by decimetres.
        stereo_center = None
        if self.args.long_range and synchronized and edge_px is not None and 8 <= edge_px <= 24:
            by_probe = {index: point[2] for index,point,_ in samples}
            if 0 in by_probe and len(by_probe) >= 3 and np.ptp(list(by_probe.values())) <= .04:
                z = by_probe[0]
                # Require the observed edge to agree with the stereo range within two pixels.
                if z > 0 and abs(marker.translation[2]/z-1)*edge_px <= 2:
                    stereo_center = z

        if stereo_center is not None and (not self.args.require_depth or result.depth[2] == 'depth confirmed'):
            def at_center_depth(pose):
                return replace(pose, translation=pose.translation*(stereo_center/pose.translation[2]))
            corrected = at_center_depth(marker)
            depth = tracker.evaluate_marker_depth(samples,corrected,self.args)
            if depth[3] is not None:
                marker = corrected
                alternatives = [at_center_depth(other) for other in alternatives]
                result.depth = depth
        result.error = marker.error
        result.marker_camera = marker.translation
        result.marker_camera_rotation = marker.rotation
        confirmed = result.depth[2] == 'depth confirmed'
        if result.quality != 'ambiguous':
            result.marker_camera_covariance = camera_measurement_covariance(marker,confirmed,result.depth[1])
        mount = self.mounts.get(mid)
        offset, camera_from_body = camera_geometry(marker,mount,self.legacy_offset)
        result.camera_point = marker.translation + offset
        if floor is None or plane is None:
            result.reason = 'floor frame unavailable'
            return result

        result.marker_world, center, body_rotation = world_geometry(marker,floor,offset,camera_from_body)
        result.marker_height = float(result.marker_world[2])
        tolerance = -2*self.args.plane_residual
        if result.marker_height < tolerance or center[2] < tolerance:
            result.reason = 'pose below floor | check size and mount'
            return result
        if self.args.require_depth and not confirmed:
            result.reason = result.depth[2]
            return result

        shifts = []
        for other in alternatives:
            other_offset, _ = camera_geometry(other,mount,self.legacy_offset)
            shifts.append(other.translation+other_offset-result.camera_point)
        if any(np.linalg.norm(shift) > self.args.ambiguity_position_m for shift in shifts):
            result.reason = 'ambiguous 3D pose'
            return result
        result.world_point = center
        if result.quality != 'ambiguous':
            result.world_marker_rotation = floor.rotation.T @ marker.rotation
            result.body_rotation = body_rotation
        result.covariance = measurement_covariance(marker,floor,plane,offset,confirmed,result.depth[1],shifts,
                                                   result.marker_camera_covariance)
        if self.args.output_mode == 'raw':
            result.noise = float(np.sqrt(np.max(np.diag(result.covariance)[:3])))
        else:
            result.noise = result.covariance[:3,:3]
        result.source = 'RGB+depth' if confirmed else 'RGB pose'
        return result

    def decorate(self, mid, now, floor, track, observation, record):
        mount = self.mounts.get(mid)
        position = record['position_m']
        if position is None and record['status'] == 'PREDICTED':
            record['status'] = 'LOST'
        predicted = position is not None and record['status'] == 'PREDICTED'
        verified = record['verified']
        prior = self.last_attitudes.get(mid)
        if prior is not None and now-prior.stamp > self.args.prediction_seconds:
            self.last_attitudes.pop(mid)
            prior = None
        quaternion = rpy = orientation_covariance = yaw = None
        orientation_valid = orientation_held = singular = False
        if verified and observation is not None and observation.world_marker_rotation is not None:
            if observation.body_rotation is not None:
                quaternion,rpy,singular = attitude(observation.body_rotation)
                yaw = float(rpy[2])
                if prior is not None and prior.quaternion is not None:
                    if quaternion @ prior.quaternion < 0:
                        quaternion = -quaternion
                    yaw = prior.yaw + (yaw-prior.yaw+180.) % 360.-180.
                orientation_covariance = observation.covariance[3:,3:]
                orientation_valid = True
            self.last_attitudes[mid] = LastAttitude(now,observation.world_marker_rotation,
                                                     quaternion,orientation_covariance,yaw)
        elif predicted and floor is not None and prior is not None and prior.quaternion is not None:
            quaternion = prior.quaternion
            yaw = prior.yaw
            orientation_covariance = prior.covariance + np.eye(3)*(now-prior.stamp)**2
            orientation_held = True

        state_covariance = getattr(track,'p',None) if position is not None else None
        measurement_cov = observation.covariance if observation is not None else None
        position_covariance = velocity_covariance = pose_covariance = None
        if state_covariance is not None:
            position_covariance = state_covariance[:3,:3]
            velocity_covariance = state_covariance[3:,3:] if record['velocity_m_s'] is not None else None
        elif verified and measurement_cov is not None:
            position_covariance = measurement_cov[:3,:3]
            previous = self.raw_covariances.get(mid)
            if record['velocity_m_s'] is not None and previous is not None and now > previous[0]:
                velocity_covariance = (position_covariance+previous[1])/(now-previous[0])**2
            self.raw_covariances[mid] = (now,position_covariance)
        if position_covariance is not None and orientation_covariance is not None:
            if self.args.output_mode == 'raw':
                pose_covariance = measurement_cov
            else:
                pose_covariance = np.zeros((6,6))
                pose_covariance[:3,:3] = position_covariance
                pose_covariance[3:,3:] = orientation_covariance

        def array(value):
            return value.tolist() if value is not None else None

        reference_point = ('drone_center' if mount is not None else
                           'marker_offset' if np.any(self.legacy_offset) else 'marker_center')
        depth_confirmed = record['depth_detail'] == 'depth confirmed'
        record.update(mount_configured=mount is not None,reference_point=reference_point,
                      predicted=predicted,observation_valid=verified,
                      marker_pose_valid=bool(observation and observation.marker_camera is not None
                                             and observation.quality != 'ambiguous'),
                      drone_center_height_m=position[2] if position is not None and mount is not None else None,
                      marker_position_camera_m=array(observation.marker_camera) if observation else None,
                      marker_quaternion_camera_xyzw=(array(attitude(observation.marker_camera_rotation)[0])
                                                     if observation and observation.marker_camera is not None
                                                     and observation.quality != 'ambiguous' else None),
                      marker_pose_covariance_camera=array(observation.marker_camera_covariance) if observation else None,
                      marker_position_world_m=array(observation.marker_world) if observation and verified else None,
                      orientation_valid=orientation_valid,orientation_held=orientation_held,euler_singular=singular,
                      rpy_deg=array(rpy),yaw_unwrapped_deg=yaw,quaternion_xyzw=array(quaternion),
                      orientation_covariance_rad2=array(orientation_covariance),
                      position_covariance_m2=array(position_covariance),
                      velocity_covariance_m2_s2=array(velocity_covariance),
                      pose_covariance=array(pose_covariance),filter_state_covariance=array(state_covariance),
                      pose_quality=observation.quality if observation else 'unavailable',
                      pose_candidates=observation.candidates if observation else 0,
                      innovation_sq=getattr(track,'innovation_sq',None),
                      filter_reset=record['status']=='DETECTED' and state_covariance is not None,
                      depth_confirmed=depth_confirmed,
                      small_marker_size_scale=observation.size_scale if observation else None)
        if 'depth_source' in record and depth_confirmed:
            record['depth_source'] = ('center' if record['center_depth_m'] is not None else
                                      'corners' if record['corner_avg_depth_m'] is not None else 'probe')

    @staticmethod
    def stamp(event, timestamp_ms, domain):
        unix = event['timestamp_unix_s']
        camera_unix = timestamp_ms/1000
        age = unix-camera_unix
        trusted = domain in ('timestamp_domain.global_time','timestamp_domain.system_time') and 0 <= age <= 5.
        event['capture_timestamp_unix_s'] = camera_unix if trusted else unix
        event['timestamp_source'] = 'sdk_rgb' if trusted else 'host_receipt'
        event['capture_to_receipt_s'] = age if trusted else 0.
        event['measurement_age_s'] = event['capture_to_receipt_s']+event['processing_age_s']

    @staticmethod
    def comparison_sample(sample, record):
        sample.update(observed=record['verified'],predicted=record['predicted'],
                      observation_age_s=record['age_s'],prediction_sigma_m=record['sigma_m'] if record['predicted'] else None)
        position, velocity = record['position_m'], record['velocity_m_s']
        for i,axis in enumerate('xyz'):
            sample[f'predicted_{axis}_m'] = position[i] if record['predicted'] else None
            sample[f'kalman_v{axis}_m_s'] = velocity[i] if velocity is not None else None

    def panel(self, image, event, health, fps, diagnostic_drops, now, flight=None):
        if image is None:
            image = np.zeros((480,640,3),np.uint8)

        def scalar(value, precision=2):
            return '--' if value is None else f'{value:.{precision}f}'

        def vector(value, precision=2):
            return '--' if value is None else ' '.join(f'{v:+.{precision}f}' for v in value)

        mode = self.args.output_mode.upper()
        lines = [f'{health} | {mode} | {fps:.1f} FPS']
        if event is None:
            lines.append('No fresh world telemetry')
        else:
            age = 1000*(max(0.,now-event['capture_monotonic_s'])+event['capture_to_receipt_s'])
            floor = event.get('floor') or {}
            lines += [
                f"{event['calibration']} | floor {scalar(floor.get('height_m'))} m | age {age:.0f} ms ({event['timestamp_source']})",
                f"Drops: mailbox {event['mailbox_drops']} | camera gap {event['camera_frame_gap']} | log {diagnostic_drops}",
                event['calibration_detail'],
            ]
            for record in event['drones']:
                xyz = record['position_m']
                label = 'CG XYZ' if record['mount_configured'] else 'Marker XYZ'
                vel = record['velocity_m_s']
                if flight is not None and xyz is not None and flight.point(xyz) is not None:
                    # 2026-12-04 (tag flightaxes): the flight system's axes (hardware.yaml mount), as the drones fly
                    xyz, label, vel = flight.point(xyz), 'FLIGHT XYZ', flight.vector(vel)
                if xyz is None and record['camera_position_m'] is not None:
                    xyz, label = record['camera_position_m'], 'CAM XYZ'
                detection = 'READ' if record['decoded'] else 'UNSEEN'
                depth = ('OK' if record['depth_confirmed'] else '--' if record['camera_depth_m'] is None else 'CHECK')
                rpy_v = record['rpy_deg']
                if flight is not None and rpy_v is not None and flight.yaw_deg() is not None:
                    rpy_v = [rpy_v[0], rpy_v[1], ((rpy_v[2] + flight.yaw_deg() + 180.) % 360.) - 180.]   # flight yaw
                rpy = (vector(rpy_v,1) if record['orientation_valid'] else
                       'HELD' if record['orientation_held'] else '--' if record['mount_configured'] else 'mount unset')
                sigma = scalar(None if record['sigma_m'] is None else record['sigma_m']*1000,1)
                lines += [
                    f"ID {record['id']} {detection} {record['status']} | {label} {vector(xyz)} m",
                    f"   RPY {rpy} | CG H {scalar(record['drone_center_height_m'])} m | Tag H {scalar(record['marker_height_m'])} m",
                    f"   V {vector(vel,1)} m/s | Depth {depth} {scalar(record['camera_depth_m'])} m | sigma {sigma} mm",
                ]
        footer = np.zeros((368,image.shape[1],3),np.uint8)
        for i,line in enumerate(lines):
            cv2.putText(footer,line,(8,18+22*i),cv2.FONT_HERSHEY_SIMPLEX,.44,(230,230,230),1)
        return np.vstack((image,footer))


def add_arguments(parser):
    parser.add_argument('--mount',action='append',nargs=7,metavar=('ID','ROLL','PITCH','YAW','DX','DY','DZ'),
                        help='Per-ID body-to-marker RPY (deg) and marker-to-center vector in body axes (m)')
    parser.add_argument('--mount-default',type=float,nargs=6,metavar=('ROLL','PITCH','YAW','DX','DY','DZ'),
                        help='Explicit mounting geometry for IDs without a --mount entry')
    parser.add_argument('--kalman-acceleration-std',type=float,default=8.,
                        help='Process acceleration standard deviation in m/s^2')
    parser.add_argument('--kalman-gate',type=float,default=16.27,
                        help='Squared Mahalanobis limit for 3D innovations; 0 disables')
    parser.add_argument('--ambiguity-px',type=float,default=.35,help='Pixel RMS margin for comparable poses')
    parser.add_argument('--ambiguity-position-m',type=float,default=.015,
                        help='Max center disagreement allowed when orientation is ambiguous')
    parser.add_argument('--attitude-rate-deg-s',type=float,default=720.,
                        help='Rotation-rate bound for selecting between ambiguous pose branches')
    parser.add_argument('--ros',action='store_true',help='Publish pose, velocity and status on ROS 2')
    parser.add_argument('--small-marker',action='store_true',
                        help='Tags up to --small-marker-max-px: position from centre ray + size/stereo range, '
                             'yaw from edges (no IPPE branch choice). For 5.5 cm tags seen from ~1.5-2.8 m')
    parser.add_argument('--small-marker-max-px',type=float,default=40.,
                        help='Mean edge length [px] up to which --small-marker geometry is used')
    parser.add_argument('--small-marker-px-sigma',type=float,default=.35,
                        help='Effective corner noise [px] of the averaged marker edge')
    parser.add_argument('--small-marker-tilt-sigma',type=float,default=.008,
                        help='Relative range error from flying tilt / print size')
    parser.add_argument('--small-marker-depth-rel-sigma',type=float,default=.01,
                        help='Stereo depth noise as a fraction of the range')
    parser.add_argument('--small-marker-floor-margin',type=float,default=.15,
                        help='Reject a small-marker height more than this below the floor; clamp smaller ones to 0')
    parser.add_argument('--small-marker-size-scale',type=float,default=1.,
                        help='Starting range correction of the size range (then learnt from stereo depth)')
    parser.add_argument('--small-marker-depth-spread',type=float,default=.05,
                        help='Max height spread [m] of the depth probes inside the marker')


def parse_mounts(args):
    def make(values):
        values = np.asarray(values,dtype=float)
        if not np.isfinite(values).all():
            raise ValueError('Mount angles and offsets must be finite')
        return Mount(rotation_rpy(values[:3]),values[3:])

    default = make(args.mount_default) if args.mount_default is not None else None
    overrides = {}
    for entry in args.mount or ():
        mid = int(entry[0])
        if mid not in args.ids or mid in overrides:
            raise ValueError('Each --mount needs a unique ID from --ids')
        overrides[mid] = make(entry[1:])
    if (overrides or default is not None) and np.any(args.marker_offset):
        raise ValueError('Use either legacy --marker-offset or body-frame --mount offsets')
    return {mid:overrides.get(mid,default) for mid in args.ids if mid in overrides or default is not None}


def main(argv=None, on_telemetry=None):
    args = tracker.parse_args(argv,extend_parser=add_arguments)
    args.output_mode = args.output_mode or 'kalman'
    try:
        mounts = parse_mounts(args)
        if args.kalman_acceleration_std <= 0 or args.ambiguity_position_m <= 0:
            raise ValueError('Acceleration standard deviation and ambiguity position tolerance must be positive')
    except ValueError as exc:
        print(f'Invalid localization configuration: {exc}',file=sys.stderr)
        return 2
    localization = DroneLocalization(args,mounts)
    if not args.ros:
        return tracker.run(args,on_telemetry,localization=localization)

    try:
        from drone_pose_ros import PosePublisher
        publisher = PosePublisher(args.ids,args.stale_seconds)
    except (ImportError,RuntimeError) as exc:
        print(f'ROS 2 unavailable: {exc}',file=sys.stderr)
        return 2

    def deliver(event):
        publisher.offer(event)
        if on_telemetry is not None:
            on_telemetry(event)
    try:
        return tracker.run(args,deliver,localization=localization)
    finally:
        publisher.close()


if __name__ == '__main__':
    raise SystemExit(main())
