"""Pure ArUco external localization. No flight commands or live JSON files."""
import argparse
import csv
from collections import Counter
from datetime import datetime
import logging
import math
from logging.handlers import QueueHandler, QueueListener, RotatingFileHandler
import os
from pathlib import Path
from queue import Full, Queue
import sys
from threading import Event, Lock, Thread
import time

import cv2
import numpy as np
import pyrealsense2 as rs

from kalman_compare import KalmanComparison, result_times
from realsense_aruco_json import detect_markers, detector_for, dictionary_for, marker_center, measure_depth_point
from swarm_world import MotionTrack, RawTrack, WorldLock, FloorCalibration, automatic_floor, floor_fit, square_pose


class Latest:
    def __init__(self):
        self.lock = Lock()
        self.value = None
        self.version = 0

    def put(self, value):
        with self.lock:
            self.value = value
            self.version += 1

    def get(self):
        with self.lock:
            return self.version, self.value


class Diagnostics(QueueHandler):
    dropped = 0

    def enqueue(self, record):
        try:
            self.queue.put_nowait(record)
        except Full:
            self.dropped += 1


class LogListener(QueueListener):
    def enqueue_sentinel(self):
        self.queue.put(self._sentinel)


class MeasurementCSV(logging.Handler):
    def __init__(self, path, output_mode=None, extra_fields=()):
        super().__init__()
        self.file = path.open('w', newline='')
        self.writer = csv.writer(self.file)
        fields = ['capture_monotonic_s','frame','world_valid','id','status','verified',
                  'xyz_m','marker_height_m','camera_depth_m','velocity_m_s','age_s',
                  'sigma_m','reprojection_px','depth_delta_m','reason',
                  'measurement_source','depth_confirmed','depth_detail',
                  'center_depth_m','corner_avg_depth_m']
        if output_mode:
            fields.extend(('depth_source','processing_ms'))
        self.writer.writerow([*fields, *extra_fields])

    def emit(self, record):
        for row in getattr(record, 'measurement_rows', ()):
            self.writer.writerow(row)

    def close(self):
        if not self.file.closed:
            self.file.close()
        super().close()


def configure_rgb(device, args, log, fps=None):
    """Use SDK-native RGB exposure units; these differ from depth exposure units."""
    sensor = device.first_color_sensor()
    exposure = getattr(args, 'rgb_exposure', None)
    gain = getattr(args, 'rgb_gain', None)
    settings = [(rs.option.exposure, exposure), (rs.option.gain, gain)]
    for option, value in settings:
        if value is None:
            continue
        if not sensor.supports(option):
            raise ValueError(f'RGB sensor does not support {option}')
        limits = sensor.get_option_range(option)
        if not limits.min <= value <= limits.max:
            raise ValueError(f'RGB {option} must be {limits.min}..{limits.max}, got {value}')
    sensor.set_option(rs.option.enable_auto_exposure, float(exposure is None))
    priority = rs.option.auto_exposure_priority
    if exposure is None and sensor.supports(priority):
        # Keep the requested frame rate in fast mode; restore the normal priority otherwise.
        sensor.set_option(priority, 0 if (fps or args.fps) == 60 else sensor.get_option_range(priority).default)
    for option, value in settings:
        if value is not None:
            sensor.set_option(option, value)
    message = ('RGB settings: auto_exposure=%g exposure=%g (SDK units) gain=%g' % (
        sensor.get_option(rs.option.enable_auto_exposure),
        sensor.get_option(rs.option.exposure), sensor.get_option(rs.option.gain)))
    log.info(message)
    print(message, flush=True)


def capture(args, mailbox, status, stop, log):
    profiles = [(640,480,args.fps)]
    if args.fps == 60:
        profiles.extend([(640,360,60),(640,480,30)])
    profiles.extend([(640,480,15),(640,360,30)])
    profiles = [(width,height,width,height,fps) for width,height,fps in profiles]
    if args.long_range:
        # Keep RGB detail on USB 2 by reducing depth bandwidth and capture rate.
        profiles = [(1280,720,1280,720,30),
                    (1280,720,480,270,15), (1280,720,848,480,10),
                    (848,480,848,480,30)] + profiles
    generation = 0
    while not stop.is_set():
        if not len(rs.context().query_devices()):
            status.put('RECONNECTING: no RealSense device')
            log.warning('no RealSense device')
            stop.wait(1)
            continue
        pipeline = None
        for width,height,depth_width,depth_height,fps in profiles:
            if stop.is_set():
                return
            try:
                pipeline = rs.pipeline()
                cfg = rs.config()
                cfg.enable_stream(rs.stream.depth,depth_width,depth_height,rs.format.z16,fps)
                cfg.enable_stream(rs.stream.color,width,height,rs.format.bgr8,fps)
                profile = pipeline.start(cfg)
                try:
                    # On a constrained link the SDK can repeat one RGB frame with fresh depth.
                    previous = None
                    deadline = time.monotonic() + 3
                    while time.monotonic() < deadline:
                        probe = pipeline.wait_for_frames(1500)
                        rgb, z = probe.get_color_frame(), probe.get_depth_frame()
                        if rgb and z:
                            numbers = rgb.frame_number, z.frame_number
                            if previous and all(a != b for a,b in zip(previous,numbers)):
                                break
                            previous = numbers
                    else:
                        raise RuntimeError('RGB and depth did not both advance')
                    del probe, rgb, z
                except RuntimeError:
                    pipeline.stop()
                    raise
                break
            except RuntimeError as exc:
                log.warning('RGB %sx%s depth %sx%s @%s failed: %s',width,height,depth_width,depth_height,fps,exc)
                pipeline = None
        if pipeline is None:
            status.put('RECONNECTING: no usable stream')
            stop.wait(1)
            continue
        generation += 1
        try:
            device = profile.get_device()
            try:
                configure_rgb(device, args, log, fps)
            except (RuntimeError, ValueError) as exc:
                message = f'RGB settings could not be applied: {exc}'
                log.warning(message)
                print(message, flush=True)
            depth = profile.get_stream(rs.stream.depth).as_video_stream_profile()
            color = profile.get_stream(rs.stream.color).as_video_stream_profile()
            info = (generation, fps, depth.intrinsics, color.intrinsics,
                    color.get_extrinsics_to(depth), depth.get_extrinsics_to(color),
                    device.first_depth_sensor().get_depth_scale())
            log.info('connected generation=%s device=%s serial=%s firmware=%s depth=%s color=%s c2d=%s scale=%s',
                     generation, device.get_info(rs.camera_info.name),
                     device.get_info(rs.camera_info.serial_number),device.get_info(rs.camera_info.firmware_version),
                     depth.intrinsics,color.intrinsics,info[4],info[6])
            status.put(f'LIVE {width}x{height}@{fps} | depth {depth_width}x{depth_height}')
            while not stop.is_set():
                frames = pipeline.wait_for_frames(1500)
                d,c = frames.get_depth_frame(),frames.get_color_frame()
                if d and c:
                    mailbox.put((time.monotonic(),time.time(),frames,info))
        except Exception:
            log.exception('capture interrupted')
            status.put('RECONNECTING: capture interrupted')
            mailbox.put(None)
        finally:
            try:
                pipeline.stop()
            except RuntimeError:
                log.exception('pipeline stop failed')
        stop.wait(.5)


def numeric(value):
    return None if value is None else np.asarray(value).round(5).tolist()


def reread_marker(image, detector, predicted, mid):
    """Deskew a small patch, decode the current image, and map its corners back."""
    target = np.float32([[24,24],[72,24],[72,72],[24,72]])
    transform = cv2.getPerspectiveTransform(np.float32(predicted),target)
    patch = cv2.warpPerspective(image,transform,(96,96),flags=cv2.INTER_CUBIC)
    for detection in detect_markers(patch,detector):
        if detection['id'] == mid and not detection['duplicate']:
            inverse = cv2.getPerspectiveTransform(target,np.float32(predicted))
            corners = cv2.perspectiveTransform(detection['corners'][None],inverse)[0]
            return dict(detection,corners=corners,center=marker_center(corners))
    # Fit the known pattern to the current pixels and verify its payload again.
    dictionary = detector.getDictionary()
    cells = dictionary.markerSize + 2
    if cells > 12:
        return None
    template = np.full((64,64),255,np.uint8)
    template[8:56,8:56] = cv2.aruco.generateImageMarker(dictionary,mid,48)
    gray = cv2.cvtColor(patch[16:80,16:80],cv2.COLOR_BGR2GRAY)
    try:
        correlation, affine = cv2.findTransformECC(template,gray,np.eye(2,3,dtype=np.float32),
            cv2.MOTION_AFFINE,(cv2.TERM_CRITERIA_COUNT|cv2.TERM_CRITERIA_EPS,12,.001))
    except cv2.error:
        return None
    if not np.isfinite(correlation) or correlation < .75 or np.linalg.det(affine[:,:2]) <= 0:
        return None
    aligned = cv2.warpAffine(gray,affine,(64,64),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP)
    means = cv2.resize(aligned[8:56,8:56],(cells,cells),interpolation=cv2.INTER_AREA)
    threshold,bits = cv2.threshold(means,0,1,cv2.THRESH_BINARY|cv2.THRESH_OTSU)
    if np.ptp(means) < 30 or bits[[0,-1],:].any() or bits[:,[0,-1]].any():
        return None
    valid, decoded_id, rotation = dictionary.identify(bits[1:-1,1:-1].copy(),0.)
    if not valid or decoded_id != mid or rotation != 0:
        return None
    fitted = cv2.transform((target-16)[None],affine) + 16
    inverse = cv2.getPerspectiveTransform(target,np.float32(predicted))
    corners = cv2.perspectiveTransform(fitted,inverse)[0]
    return dict(id=mid,corners=corners,center=marker_center(corners),duplicate=False)


def front_direction(corners, offset_deg):
    """Image direction of the drone's NOSE: from the tag centre through the middle of its TOP edge (ArUco corners
    0-1), turned by the mount offset (CCW seen from above, the same sign as hardware.yaml marker_yaw_offset_deg).
    The camera looks down, so a CCW turn seen from above is also CCW on the screen (image y points down)."""
    corners = np.asarray(corners,dtype=float).reshape(4,2)
    center = corners.mean(axis=0)
    top = (corners[0]+corners[1])/2-center
    a = math.radians(offset_deg)
    nose = np.array([top[0]*math.cos(a)+top[1]*math.sin(a), -top[0]*math.sin(a)+top[1]*math.cos(a)])
    norm = np.linalg.norm(nose)
    return center, (nose/norm if norm > 1e-9 else np.array([0.,-1.]))


def draw_front(display, corners, offset_deg, world_marker_rotation=None, frame_yaw_deg=None):
    """Red arrow from the tag to the drone's nose, a red dot on the nose-side edge and the world heading."""
    center, nose = front_direction(corners,offset_deg)
    edge = float(np.linalg.norm(np.roll(np.asarray(corners,dtype=float).reshape(4,2),-1,axis=0)
                                -np.asarray(corners,dtype=float).reshape(4,2),axis=1).mean())
    length = max(28.,3.*edge)
    tip = center+nose*length
    cv2.arrowedLine(display,tuple(np.rint(center).astype(int)),tuple(np.rint(tip).astype(int)),(0,0,255),2,
                    tipLength=.3)
    cv2.circle(display,tuple(np.rint(center+nose*edge*.5).astype(int)),3,(0,0,255),-1)
    text = 'FRONT'
    if world_marker_rotation is not None:
        x_axis = world_marker_rotation[:,0]
        heading = math.degrees(math.atan2(x_axis[1],x_axis[0]))+90.+offset_deg   # top edge = marker +y
        if frame_yaw_deg is not None:
            heading += frame_yaw_deg          # flight-frame heading (tag flightaxes)
        text += f' {((heading+180.)%360.)-180.:+.0f} deg'
    cv2.putText(display,text,tuple(np.rint(tip+nose*8+[-20,4]).astype(int)),0,.45,(0,0,255),1)


_PATTERNS = {}


def marker_pattern(dictionary, mid):
    """(markerSize+2)^2 cell pattern of `mid` incl. the black border, True = white."""
    key = (id(dictionary), mid)
    if key not in _PATTERNS:
        cells = dictionary.markerSize+2
        image = cv2.aruco.generateImageMarker(dictionary,mid,cells*10)
        _PATTERNS[key] = cv2.resize(image,(cells,cells),interpolation=cv2.INTER_AREA) > 127
    return _PATTERNS[key]


def read_cells(gray, corners, cells, per_cell=8):
    """Mean brightness of the central part of every cell of the quad (outer black-border corners)."""
    size = cells*per_cell
    target = np.float32([[0,0],[size,0],[size,size],[0,size]])
    transform = cv2.getPerspectiveTransform(np.float32(corners),target)
    patch = cv2.warpPerspective(gray,transform,(size,size),flags=cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
    inner = slice(per_cell//4,per_cell-per_cell//4)
    return patch.reshape(cells,per_cell,cells,per_cell)[:,inner,:,inner].mean(axis=(1,3))


def verify_quad(gray, corners, dictionary, mid, others, max_errors=3):
    """'bits' when the cells match `mid` (<= max_errors of the inner cells, border black, clearly better than any other
    expected ID and any other rotation), 'blurred' when the cells are too smeared to read, else None (wrong pattern)."""
    pattern = marker_pattern(dictionary,mid)
    cells = pattern.shape[0]
    means = read_cells(gray,corners,cells)
    if np.ptp(means) < 18:
        return 'blurred'
    bits = means > (means.min()+means.max())/2
    border = np.r_[bits[0],bits[-1],bits[1:-1,0],bits[1:-1,-1]]
    if border.sum() > 6:                     # >6 of 20 light border cells: not an ArUco square (blur lightens a few)
        return None
    inner = bits[1:-1,1:-1]
    errors = int(np.sum(inner != pattern[1:-1,1:-1]))
    rivals = [int(np.sum(np.rot90(inner,k) != pattern[1:-1,1:-1])) for k in (1,2,3)]
    rivals += [int(np.sum(inner != marker_pattern(dictionary,o)[1:-1,1:-1])) for o in others if o != mid]
    if errors <= max_errors and all(errors+2 <= r for r in rivals):
        return 'bits'
    return 'blurred' if errors <= cells and np.ptp(means) < 40 else None


def order_like(candidate, predicted):
    """Cyclic order (and winding) of `candidate` that best matches the predicted corners; returns (corners, mean px)."""
    best = None
    for corners in (candidate, candidate[::-1]):
        for k in range(4):
            c = np.roll(corners,-k,axis=0)
            error = float(np.linalg.norm(c-predicted,axis=1).mean())
            if best is None or error < best[1]:
                best = (c,error)
    return best


def dark_squares(gray, predicted):
    """Outer squares of dark blobs at 35/50/65 % between the tag's black and the local background.

    A symmetric blur keeps the 50 % level on the true edge, so this still finds a square that the adaptive-threshold
    contour search of ArUco loses. Only blobs overlapping the predicted centre are returned.
    """
    centre = predicted.mean(axis=0)
    mask = np.zeros(gray.shape,np.uint8)
    cv2.fillConvexPoly(mask,np.rint(predicted).astype(np.int32),1)
    inside = gray[mask > 0]
    if inside.size < 16:
        return []
    dark,light = float(np.percentile(inside,5)),float(np.percentile(gray[mask == 0],60))
    if light-dark < 25:
        return []
    edge = float(np.linalg.norm(np.roll(predicted,-1,axis=0)-predicted,axis=1).mean())
    k = max(3,int(round(edge*.45))) | 1
    close = cv2.getStructuringElement(cv2.MORPH_RECT,(k,k))
    out = []
    for level in (.35,.5,.65):
        binary = (gray < dark+level*(light-dark)).astype(np.uint8)
        binary = cv2.morphologyEx(binary,cv2.MORPH_CLOSE,close)      # fill the white data cells inside the tag
        contours,_ = cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            if len(contour) < 4 or cv2.pointPolygonTest(contour,tuple(map(float,centre)),False) < 0:
                continue
            hull = cv2.convexHull(contour)
            quad = cv2.approxPolyDP(hull,.08*cv2.arcLength(hull,True),True).reshape(-1,2)
            if len(quad) != 4:
                quad = cv2.boxPoints(cv2.minAreaRect(contour))
            out.append(np.float32(quad).reshape(4,1,2))
    return out


def track_quad(image, detector, mid, predicted, last_edge, gate, others, allow_blurred, contrast=None):
    """Follow a known marker by its black SQUARE when its bits do not decode (blur, 10-20 px tags).

    The square comes from ArUco's own rejected candidates in a window around the prediction (2x upscaled for small
    tags); it must match the predicted position, size and shape, then its cells are checked against `mid`.
    """
    height,width = image.shape[:2]
    low = np.floor(predicted.min(axis=0)-gate-.6*last_edge).astype(int)
    high = np.ceil(predicted.max(axis=0)+gate+.6*last_edge).astype(int)
    x,y = np.maximum(low,0)
    right,bottom = np.minimum(high,[width,height])
    if right-x < 12 or bottom-y < 12:
        return None
    gray = cv2.cvtColor(image[y:bottom,x:right],cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image[y:bottom,x:right]
    work = contrast.apply(gray) if contrast is not None else gray
    scale = 2 if last_edge < 30 else 1
    if scale > 1:
        work = cv2.resize(work,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
    corners,ids,rejected = detector.detectMarkers(work)
    pool = list(rejected)+([c for c,i in zip(corners,ids.ravel()) if int(i) == mid] if ids is not None else [])
    plain = gray if scale == 1 else cv2.resize(gray,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
    pool += dark_squares(plain,((predicted-[x,y])+.5)*scale-.5)       # same (upscaled) frame as `rejected`
    local = predicted-[x,y]
    best = None
    for candidate in pool:
        c = (np.asarray(candidate,dtype=np.float32).reshape(4,2)+.5)/scale-.5
        if not cv2.isContourConvex(np.rint(c*8).astype(np.int32)):
            continue
        sides = np.linalg.norm(np.roll(c,-1,axis=0)-c,axis=1)
        edge = float(sides.mean())
        if not .7*last_edge <= edge <= 1.4*last_edge or np.ptp(sides) > .4*edge:
            continue
        c,error = order_like(c,local)
        if error <= gate and (best is None or error < best[1]):
            best = (c,error)
    if best is None:
        return None
    refined = cv2.cornerSubPix(gray.astype(np.float32) if gray.dtype != np.uint8 else gray,
                               best[0].reshape(-1,1,2).astype(np.float32),(2,2),(-1,-1),
                               (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_COUNT,20,.01)).reshape(4,2)
    if np.linalg.norm(refined-best[0],axis=1).max() > 1.5:   # sub-pixel step ran off the square: keep the raw corners
        refined = best[0]
    verdict = verify_quad(gray,refined,detector.getDictionary(),mid,others)
    if verdict is None or (verdict == 'blurred' and not allow_blurred):
        return None
    refined = refined+np.float32([x,y])
    return dict(id=mid,corners=refined,center=marker_center(refined),duplicate=False,
                tracked='quad-bits' if verdict == 'bits' else 'quad-geometry')


def search(image, detector, expected, history, now, full, *, contrast=None, quad=None):
    """Use recent image motion to size crops, with immediate full-frame fallback."""
    if not history or (full and contrast is None):
        return detect_markers(image,detector)
    detections = detect_markers(image,detector) if full else []
    seen = {d['id'] for d in detections}
    missed = False
    height,width = image.shape[:2]
    for mid in expected:
        if mid in seen or mid not in history:
            continue
        stamp, corners, velocity = history[mid]
        dt = now-stamp
        if dt > (.5 if contrast is not None else .15):
            missed = True
            continue
        shift = velocity*dt
        if contrast is not None and np.max(np.ptp(corners,axis=0)) < 80:
            decoded = reread_marker(image,detector,corners+shift,mid)
            if decoded is not None:
                detections.append(decoded)
                continue
        padding = 18 + np.linalg.norm(shift)*.5 + 160*dt
        low = np.floor((corners+shift).min(axis=0)-padding).astype(int)
        high = np.ceil((corners+shift).max(axis=0)+padding).astype(int)
        x,y = np.maximum(low,0)
        right,bottom = np.minimum(high,[width,height])
        if right-x < 16 or bottom-y < 16:
            missed = True
            continue
        candidates = [d for d in detect_markers(image[y:bottom,x:right],detector)
                      if d['id']==mid and not d['duplicate']]
        if not candidates and contrast is not None:
            candidates = [d for d in recover_markers(image[y:bottom,x:right],detector,
                          contrast,None,None,{mid},upscale=True) if not d['duplicate']]
        if len(candidates)!=1 and quad is not None:
            verified_at = quad['verified'].get(mid)
            last_edge = float(np.linalg.norm(np.roll(corners,-1,axis=0)-corners,axis=1).mean())
            gate = max(4.,.35*last_edge)+.5*np.linalg.norm(shift)+60*dt
            tracked = track_quad(image,detector,mid,corners+shift,last_edge,gate,expected,
                                 verified_at is not None and now-verified_at <= quad['blur_s'],contrast)
            if tracked is not None:
                detections.append(tracked)
                continue
        if len(candidates)!=1:
            missed = True
            continue
        d = candidates[0]
        d['corners'] += np.array([x,y],dtype=np.float32)
        d['center'] = (np.asarray(d['center'])+[x,y]).tolist()
        detections.append(d)
    if missed and not full and (not detections or contrast is None):
        seen = {d['id'] for d in detections}
        detections.extend(d for d in detect_markers(image,detector) if d['id'] not in seen)
    return detections


def pose_pixels(corners, intrinsics, matrix):
    """Convert native RGB pixels to ideal pixels for OpenCV pose estimation."""
    if intrinsics.model == rs.distortion.modified_brown_conrady:
        return cv2.undistortPoints(np.asarray(corners,dtype=float).reshape(-1,1,2),
                                  matrix,np.array(intrinsics.coeffs),P=matrix).reshape(-1,2)
    rays = np.array([rs.rs2_deproject_pixel_to_point(intrinsics,p.tolist(),1.)
                     for p in np.asarray(corners)])
    return rays[:,:2]/rays[:,2,None]*[intrinsics.fx,intrinsics.fy]+[intrinsics.ppx,intrinsics.ppy]


def rgb_rectification(intrinsics):
    """Map ideal RGB pixels back to native pixels with the SDK lens model."""
    if intrinsics.model == rs.distortion.none or not any(intrinsics.coeffs):
        return None
    rows, cols = np.indices((intrinsics.height, intrinsics.width), dtype=np.float32)
    rays = np.stack(((cols-intrinsics.ppx)/intrinsics.fx,
                     (rows-intrinsics.ppy)/intrinsics.fy, np.ones_like(rows)), axis=-1)
    pixels = np.array([rs.rs2_project_point_to_pixel(intrinsics, ray)
                       for ray in rays.reshape(-1, 3).tolist()], dtype=np.float32)
    return cv2.convertMaps(pixels.reshape(intrinsics.height, intrinsics.width, 2),
                           None, cv2.CV_16SC2)


def recover_markers(image, detector, contrast, intrinsics, rectification, missing, *, upscale=False):
    """Try a contrast-enhanced, lens-corrected decode for missing IDs."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if rectification is not None:
        gray = cv2.remap(gray, *rectification, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    recovered = []
    enhanced = contrast.apply(gray)
    corners, ids, rejected = detector.detectMarkers(enhanced)
    counts = Counter(int(mid) for mid in ids.ravel()) if ids is not None else Counter()
    detections = []
    if ids is not None:
        detections = [dict(id=int(mid), corners=c.reshape(4,2), center=marker_center(c),
                           duplicate=counts[int(mid)] > 1) for c, mid in zip(corners,ids.ravel())]
    remaining = missing.difference(d['id'] for d in detections)
    if upscale and remaining:
        # Enlarge candidate regions, keeping full-frame retries bounded at HD resolution.
        height, width = enhanced.shape
        candidates = sorted(rejected, key=cv2.contourArea, reverse=True)
        retry_deadline = time.monotonic() + .010
        retries = 0
        for candidate in candidates:
            x, y, w, h = cv2.boundingRect(candidate)
            if min(w,h) < 8 or max(w,h) > 180 or max(w,h) > 3*min(w,h):
                continue
            padding = max(8, int(.4*max(w,h)))
            left, top = max(0,x-padding), max(0,y-padding)
            crop = enhanced[top:min(height,y+h+padding),left:min(width,x+w+padding)]
            scale = 3 if max(w,h) < 40 else 2
            enlarged = cv2.resize(crop,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
            for detection in detect_markers(enlarged,detector):
                if detection['id'] in remaining:
                    corners = (detection['corners']+.5)/scale-.5+np.float32([left,top])
                    detections.append(dict(detection,corners=corners,center=marker_center(corners)))
                    remaining.remove(detection['id'])
            if remaining:
                native = gray[top:min(height,y+h+padding),left:min(width,x+w+padding)]
                native = cv2.resize(native,None,fx=2,fy=2,interpolation=cv2.INTER_CUBIC)
                native = cv2.addWeighted(native,1.6,cv2.GaussianBlur(native,(0,0),1),-.6,0)
                for detection in detect_markers(native,detector):
                    if detection['id'] in remaining:
                        corners = (detection['corners']+.5)/2-.5+np.float32([left,top])
                        detections.append(dict(detection,corners=corners,center=marker_center(corners)))
                        remaining.remove(detection['id'])
            retries += 1
            if not remaining or retries >= 16 or time.monotonic() >= retry_deadline:
                break
    for detection in detections:
        if detection['id'] not in missing:
            continue
        if rectification is not None:
            # Keep telemetry, ROI history and depth lookup in native RGB coordinates.
            corners = detection['corners']
            native = np.array([rs.rs2_project_point_to_pixel(intrinsics,
                               [(x-intrinsics.ppx)/intrinsics.fx, (y-intrinsics.ppy)/intrinsics.fy, 1.])
                               for x, y in corners], dtype=np.float32)
            detection = dict(detection, corners=native, center=marker_center(native))
        recovered.append(detection)
    return recovered


def sample_marker_depth(raw, depth_data, scale, di, ci, c2d, d2c,
                        rgb_rotation, rgb_translation, corners, center, args):
    """Find corresponding RGB-space depth points once per marker."""
    # Try the centre first. Dark or reflective centres often leave depth holes.
    corners = np.ascontiguousarray(corners, dtype=np.float32)
    probes = [center, *(0.6*np.asarray(center) + 0.4*corners)]
    points = []
    for index, probe in enumerate(probes):
        pixel = rs.rs2_project_color_pixel_to_depth_pixel(
            depth_data, scale, .15, args.max_range, di, ci, c2d, d2c, list(probe))
        sample = measure_depth_point(raw, pixel, di, depth_scale=scale)
        if not sample['valid']:
            continue
        point = sample['position_camera_m']
        rgb_point = rgb_rotation @ np.array([point['x'], point['y'], point['z']]) + rgb_translation
        if rgb_point[2] <= 0:
            continue
        projected = rs.rs2_project_point_to_pixel(ci, rgb_point.tolist())
        if not np.isfinite(projected).all() or np.linalg.norm(np.asarray(projected)-probe) > 5:
            continue
        if cv2.pointPolygonTest(corners, tuple(projected), False) < 0:
            continue
        points.append((index, rgb_point, point['z']))
    return points


def evaluate_marker_depth(points, marker_pose, args):
    normal = marker_pose.rotation[:, 2]
    plane_distance = float(normal @ marker_pose.translation)
    confirmed = [None]*5
    best_depth = best_delta = None
    failure = 'no usable depth inside marker'
    for index, rgb_point, depth in points:
        ray = rgb_point / rgb_point[2]
        denominator = float(normal @ ray)
        if abs(denominator) < 1e-6:
            continue
        # Compare at this probe's location on the tilted marker plane.
        expected_depth = plane_distance/denominator
        if expected_depth <= 0:
            continue
        delta = abs(float(rgb_point[2]) - expected_depth)
        if best_delta is None or delta < best_delta:
            best_depth, best_delta = depth, delta
        tolerance = min(args.depth_agreement, max(.025, .1*expected_depth))
        if delta <= tolerance:
            confirmed[index] = (depth, delta)
        else:
            failure = 'depth/pose disagree'
    center = confirmed[0]
    corner_samples = [sample for sample in confirmed[1:] if sample is not None]
    corner_average = None
    if len(corner_samples) == 4:
        depths, errors = zip(*corner_samples)
        corner_average = (sum(depths)/4, sum(errors)/4)
    preferred = center or corner_average or (corner_samples[0] if corner_samples else None)
    if preferred is not None:
        depth, delta = preferred
        return depth, delta, 'depth confirmed', center[0] if center else None, corner_average[0] if corner_average else None
    return best_depth, best_delta, failure, None, None


def check_marker_depth(raw, depth_data, scale, di, ci, c2d, d2c,
                       rgb_rotation, rgb_translation, corners, center, marker_pose, args):
    points = sample_marker_depth(raw,depth_data,scale,di,ci,c2d,d2c,
                                rgb_rotation,rgb_translation,corners,center,args)
    return evaluate_marker_depth(points,marker_pose,args)


def process(args, incoming, outgoing, stop, log, comparison=None, localization=None):
    flight_frame = FlightFrame(args.flight_frame_config) if getattr(args,'flight_frame_config','') else None   # tag flightaxes (own instance: worker thread)
    guide = PlacementGuide(args.mission_config, len(args.ids)) if getattr(args,'mission_config','') else None   # tag guide
    front_offsets = {int(mid): float(deg) for mid,deg in getattr(args,'front_offset',None) or ()}
    detector = detector_for(args.dictionary)
    if args.long_range:
        parameters = detector.getDetectorParameters()
        parameters.adaptiveThreshWinSizeMin = 3
        parameters.adaptiveThreshWinSizeMax = 53
        parameters.adaptiveThreshWinSizeStep = 10
        parameters.minMarkerPerimeterRate = .012
        parameters.cornerRefinementWinSize = 3
        detector.setDetectorParameters(parameters)
    if getattr(args,'tiny_cells',False):
        # 2026-12-02 (pluto-swarm-sim, on request): 58 mm tags at 2.94 m are only 11-12 px on the floor (2 px per cell).
        # Sample each cell 8x8 instead of 4x4 and read only its centre (ignore 30 % margins instead of 13 %).
        # Offline synthetic 11/12/14 px tags: decode 56/77/43 % -> 82/94/74 %, no wrong ids; +1.6 ms per 1280x720 frame.
        parameters = detector.getDetectorParameters()
        parameters.perspectiveRemovePixelPerCell = 8
        parameters.perspectiveRemoveIgnoredMarginPerCell = .30
        detector.setDetectorParameters(parameters)
    if getattr(args,'corner_refine','none') == 'subpix':
        # 2026-12-02 (pluto-swarm-sim, on request): sub-pixel corner refinement for position / size-range accuracy.
        # Window 3 px (set above for --long-range) suits ~15-25 px markers; --corner-refine none = old behaviour.
        parameters = detector.getDetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        parameters.cornerRefinementWinSize = min(int(parameters.cornerRefinementWinSize), 3)
        parameters.cornerRefinementMinAccuracy = .01
        parameters.cornerRefinementMaxIterations = 30
        detector.setDetectorParameters(parameters)
    contrast = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8,8))
    world = FloorCalibration(args) if args.calibration_mode == "floor" else WorldLock(args)
    output_mode = args.output_mode

    def make_track(dimensions=3):
        if localization is not None:
            return localization.make_track()
        return RawTrack() if output_mode == 'raw' else MotionTrack(dimensions)

    tracks = {i: make_track() for i in args.ids}
    depth_ids = ([] if localization is not None else args.ids if output_mode else
                 [comparison.marker_id] if comparison is not None else [])
    depth_tracks = {}
    rng = np.random.default_rng(42)
    version = generation = dropped = 0
    last_frame = None
    last_floor_check = None
    floor_depth_detail = ''
    history = {}
    verified_at = {}
    processed = 0
    last_log = last_csv = 0.
    previous_state = previous_tracks = None
    state_since = time.monotonic()
    while not stop.is_set():
        seq, packet = incoming.get()
        if seq == version:
            stop.wait(.002)
            continue
        dropped += max(0,seq-version-1)
        version = seq
        if packet is None:
            outgoing.put(None)
            continue
        now, unix, frames, info = packet
        try:
            gen,fps,di,ci,c2d,d2c,scale = info
            if generation != gen:
                depth_tracks = {i: make_track(1) for i in depth_ids}
                if generation and args.calibration_mode == 'floor':
                    # The camera could have moved while the stream was disconnected.
                    world = FloorCalibration(args)
                    tracks = {i: make_track() for i in args.ids}
                    previous_state = None
                if localization is not None and generation:
                    localization.reset()
                    if args.calibration_mode == 'marker':
                        tracks = {i: make_track() for i in args.ids}
                    log.info('localization reset: camera stream generation changed')
                last_frame = None
                last_floor_check = None
                floor_depth_detail = ''
                history.clear()
                rows, cols = np.mgrid[8:di.height:16,8:di.width:16]
                rays = np.array([rs.rs2_deproject_pixel_to_point(di,[int(x),int(y)],1.)
                                 for x,y in zip(cols.flat,rows.flat)])
                k = np.array([[ci.fx,0,ci.ppx],[0,ci.fy,ci.ppy],[0,0,1.]])
                dist = np.zeros(5)
                r_dc = np.array(d2c.rotation).reshape(3,3,order='F')
                t_dc = np.array(d2c.translation)
                rectification = rgb_rectification(ci)
                generation = gen  # Commit only after all camera geometry is ready.
            depth,color = frames.get_depth_frame(),frames.get_color_frame()
            frame = color.get_frame_number()
            if last_frame == frame:
                continue
            camera_gap = max(0,frame-last_frame-1) if last_frame is not None else 0
            last_frame = frame
            raw = np.asanyarray(depth.get_data())
            image = np.asanyarray(color.get_data())
            expected = args.ids+([args.reference_id] if args.calibration_mode == 'marker' else [])
            detections = search(image,detector,expected,history,now,processed%args.full_every==0,
                                contrast=contrast if args.long_range else None,
                                quad=dict(verified=verified_at,blur_s=args.quad_blur_seconds)
                                if args.quad_track else None)
            missing = set(expected).difference(d['id'] for d in detections)
            recovery_due = processed % (args.full_every if args.long_range else 2) == 0
            if missing and (recovery_due or (not args.long_range and missing.intersection(history))):
                detections += recover_markers(image,detector,contrast,ci,rectification,missing,
                                              upscale=args.long_range)
            processed += 1
            found = {d['id']:d for d in detections if d['id'] in expected}
            next_history = {mid: entry for mid,entry in history.items()
                            if mid not in found and now-entry[0] < (.5 if args.long_range else .15)}
            for mid,d in found.items():
                if not d['duplicate']:
                    old = history.get(mid)
                    speed = ((d['corners']-old[1]).mean(axis=0)/max(.01,now-old[0])
                             if old else np.zeros(2))
                    next_history[mid] = (now,d['corners'],speed)
            history = next_history
            for mid,d in found.items():
                if not d['duplicate'] and d.get('tracked') != 'quad-geometry':
                    verified_at[mid] = now          # decoded or cell-verified: identity confirmed at this time
            depth_domain, rgb_domain = depth.get_frame_timestamp_domain(), color.get_frame_timestamp_domain()
            depth_timestamp, rgb_timestamp = depth.get_timestamp(), color.get_timestamp()
            synchronized = depth_domain == rgb_domain and abs(depth_timestamp-rgb_timestamp) <= 1000/fps
            ref = found.get(args.reference_id) if args.calibration_mode == 'marker' else None
            candidate = plane = None
            calibration_detail = f"Need fixed floor marker ID {args.reference_id}"
            if ref:
                calibration_detail = 'Reference duplicate' if ref['duplicate'] else 'RGB/depth not synchronized'
            if ref and not ref['duplicate'] and synchronized:
                calibration_detail = 'Reference seen; check printed size, floor depth and plane agreement'
            # A fixed mount needs floor checks at 10 Hz. Marker processing uses every frame.
            check_floor = (last_floor_check is None
                           or frame-last_floor_check >= max(1,round(fps/10)) or not synchronized)
            if synchronized and (check_floor if args.calibration_mode == 'floor' else ref and not ref['duplicate']):
                z = raw[rows,cols].ravel()*scale
                valid = (z>.15)&(z<args.max_range)
                points = (rays[valid]*z[valid,None])@r_dc.T+t_dc
            if args.calibration_mode == 'floor':
                if check_floor:
                    if synchronized:
                        candidate,plane = automatic_floor(points,args,rng,world.anchor)
                        floor_depth_detail = ''
                        if candidate is None and world.anchor is None:
                            available = z[z>.15]
                            if available.size:
                                floor_depth_detail = f' | {valid.sum()}/{valid.size} valid samples, depth median {np.median(available):.1f}m'
                    pose = world.update(now,candidate,plane,synchronized=synchronized)
                    last_floor_check = frame if synchronized else None
            elif ref and not ref['duplicate'] and synchronized:
                for pose in square_pose(pose_pixels(ref['corners'],ci,k),args.reference_size,k,dist,args.max_reprojection):
                    fit = floor_fit(points,pose,args.plane_residual,args.min_floor_points,rng)
                    if fit and args.min_height <= fit['height_m'] <= args.max_height:
                        candidate,plane = pose,fit
                        break
            if args.calibration_mode == 'floor':
                calibration_detail = world.reason + (floor_depth_detail if synchronized else '')
                if world.saved_floor is not None:
                    plane = world.saved_floor
            else:
                pose = world.update(now,candidate)
            if args.calibration_mode == 'marker' and candidate is not None:
                calibration_detail = world.reason + f" | accepted {world.evidence.get('consensus', 0)}"

            if world.state != previous_state:
                log.info('calibration %s -> %s previous_duration_s=%.3f capture=%.6f reason=%s evidence=%s floor=%s',
                         previous_state,world.state,now-state_since,now,world.reason,world.evidence,plane)
                if world.state == 'CALIBRATION_LOCKED':
                    log.info('saved floor transform rotation=%s translation=%s',pose.rotation.tolist(),pose.translation.tolist())
                    if localization is not None:
                        localization.reset()
                        tracks = {i: make_track() for i in args.ids}
                        log.info('localization reset: reference acquired or relocalized')
                previous_state,state_since = world.state,now
            display = image.copy() if not args.headless else None
            records = []
            sample = None
            if display is not None and ref:
                cv2.polylines(display,[np.rint(ref['corners']).astype(np.int32)],True,(255,200,0),2)
                cv2.putText(display,f"FLOOR ID {args.reference_id}",tuple(np.rint(ref['corners'][0]).astype(int)),
                            0,.45,(255,200,0),1)
            if display is not None and pose is not None:
                flight_axes = flight_frame.axes_in_tracker() if flight_frame is not None else None
                axis_world = flight_axes if flight_axes is not None else np.array([[0.,0,0],[.25,0,0],[0,.25,0]])
                axis_camera = axis_world @ pose.rotation.T + pose.translation
                axis = np.array([rs.rs2_project_point_to_pixel(ci,p.tolist()) for p in axis_camera])
                o,x,y = np.rint(axis).astype(int)
                for end,label in [(x,'X'),(y,'Y')]:
                    cv2.arrowedLine(display,tuple(o),tuple(end),(0,255,255),2)
                    cv2.putText(display,label,tuple(end),0,.45,(0,255,255),1)
                # 2026-12-05 (tag noguide, on request): start spots (LINE / CIRCLE) no longer drawn in the window.
                # Undo: uncomment the two lines below.
                # if guide is not None and flight_frame is not None:
                #     guide.draw(display,pose,ci,flight_frame)        # tag guide: start spots for line / circle
            for mid,size in zip(args.ids,args.marker_sizes):
                d = found.get(mid)
                measurement = marker_height = optical = error = delta = None
                center_depth = corner_avg_depth = None
                camera_position = candidate_height = None
                measurement_source = depth_detail = None
                reason = 'marker not decoded'
                sigma = .03
                observation = None
                if d and d['duplicate']:
                    reason = 'duplicate ID'
                elif d:
                    ideal_corners = pose_pixels(d['corners'],ci,k)
                    options = square_pose(ideal_corners,size,k,dist,
                                          args.max_reprojection,relative_error=.02,
                                          with_jacobian=localization is not None)
                    edge_px = np.linalg.norm(np.roll(d['corners'],-1,axis=0)-d['corners'],axis=1).mean()
                    small = localization is not None and localization.uses_small_marker(edge_px)
                    if not options and not small:
                        reason = 'unreliable marker pose'
                    elif localization is not None:
                        points = (sample_marker_depth(raw,depth.get_data(),scale,di,ci,c2d,d2c,r_dc,t_dc,
                                                      d['corners'],d['center'],args) if synchronized else [])
                        if small:
                            observation = localization.observe_small(mid,now,ideal_corners,k,size,pose,plane,
                                                                     points,synchronized)
                        else:
                            observation = localization.observe(mid,now,options,pose,plane,points,synchronized,
                                                               edge_px=edge_px)
                        optical,delta,depth_detail,center_depth,corner_avg_depth = observation.depth
                        camera_position,marker_height = observation.camera_point,observation.marker_height
                        measurement,measurement_source = observation.world_point,observation.source
                        error,reason,sigma = observation.error,observation.reason,observation.noise
                    else:
                        marker = options[0]
                        error = marker.error
                        if not .15 <= marker.translation[2] <= args.max_range:
                            reason = 'marker pose out of camera range | check size'
                        else:
                            camera_position = marker.translation + marker.rotation @ args.marker_offset
                            if synchronized:
                                optical,delta,depth_detail,center_depth,corner_avg_depth = check_marker_depth(
                                    raw,depth.get_data(),scale,di,ci,c2d,d2c,r_dc,t_dc,
                                    d['corners'],d['center'],marker,args)
                            else:
                                depth_detail = 'unsynchronized RGB/depth'
                        if camera_position is not None:
                            candidate_height = None if pose is None else float(pose.world(marker.translation)[2])
                            reason = ('floor frame unavailable' if candidate_height is None
                                      else 'marker pose below floor | check size')
                        if candidate_height is not None and candidate_height >= -args.plane_residual*2:
                            confirmed = depth_detail == 'depth confirmed'
                            if confirmed or not args.require_depth:
                                marker_height = candidate_height
                                measurement = pose.world(camera_position)
                                measurement_source = 'RGB+depth' if confirmed else 'RGB pose'
                                sigma = (.015 + delta/2 if confirmed else .05) + plane['rms_m']
                                if error > args.max_reprojection:
                                    sigma *= error/args.max_reprojection
                                reason = None
                            else:
                                reason = depth_detail
                compare_this = comparison is not None and mid == comparison.marker_id
                raw_ready = time.monotonic() if compare_this else None
                track = tracks[mid]
                state,position,velocity,uncertainty = track.step(now,measurement,sigma,args.prediction_seconds,args.speed_limit)
                if pose is None:
                    position = velocity = uncertainty = None
                verified = state in ('DETECTED','TRACKED') and pose is not None
                if measurement is not None and not verified:
                    reason = getattr(track,'rejection',None) or 'motion gate rejected observation'
                depth_source = None
                depth_fresh = False
                if mid in depth_tracks:
                    if compare_this:
                        raw_depth = center_depth if comparison.depth_key == 'center_depth_m' else corner_avg_depth
                    else:
                        raw_depth = optical if depth_detail == 'depth confirmed' else None
                    depth_measurement = np.array([raw_depth]) if raw_depth is not None else None
                    depth_state, estimated_depth, _, _ = depth_tracks[mid].step(
                        now,depth_measurement,args.compare_depth_sigma,args.prediction_seconds,args.speed_limit)
                    depth_fresh = depth_state in ('DETECTED','TRACKED')
                    depth_output = float(estimated_depth[0]) if depth_fresh else None
                if compare_this:
                    if localization is not None:
                        raw_depth = center_depth if comparison.depth_key == 'center_depth_m' else corner_avg_depth
                        depth_output = None  # Optical depth is a separate measurement, not a second altitude filter.
                        depth_state = 'MEASURED' if raw_depth is not None else 'LOST'
                    kalman_ready = time.monotonic()
                    sample = dict(frame=frame,capture_s=now,generation=gen,profile_fps=fps,
                                  world_valid=pose is not None,calibration=world.state,
                                  xyz_state=state,xyz_reason=reason,depth_state=depth_state,
                                  depth_detail=depth_detail,raw_depth_m=raw_depth,
                                  kalman_depth_m=depth_output)
                    for index, axis_name in enumerate('xyz'):
                        sample[f'raw_{axis_name}_m'] = float(measurement[index]) if measurement is not None else None
                        sample[f'kalman_{axis_name}_m'] = float(position[index]) if verified else None
                    sample.update(result_times(now,unix,raw_ready,kalman_ready,
                                               (rgb_timestamp,str(rgb_domain)),(depth_timestamp,str(depth_domain)),
                                               raw_xyz=measurement is not None,raw_depth=raw_depth is not None,
                                               paired_xyz=verified,paired_depth=depth_fresh))
                if output_mode and localization is None:
                    optical = depth_output
                    if depth_fresh:
                        depth_source = ('center' if center_depth is not None else
                                        'corners' if corner_avg_depth is not None else 'probe')
                    elif raw_depth is not None:
                        depth_detail = 'depth motion gate rejected observation'
                    # Use fresh-only outputs in both standalone runs.
                    if not verified:
                        state,position,velocity,uncertainty = 'LOST',None,None,None
                if not verified:
                    marker_height = None
                record = dict(id=mid,decoded=d is not None,status=state,verified=verified,position_m=numeric(position),
                              measured_position_m=numeric(measurement) if verified else None,
                              camera_position_m=numeric(camera_position),
                              marker_height_m=marker_height,camera_depth_m=optical,velocity_m_s=numeric(velocity),
                              center_depth_m=center_depth,corner_avg_depth_m=corner_avg_depth,
                              sigma_m=uncertainty,age_s=None if track.observed is None else now-track.observed,
                              measurement_source=measurement_source if verified else None,
                              depth_confirmed=(depth_fresh if output_mode and localization is None
                                               else verified and measurement_source == 'RGB+depth'),
                              depth_detail=depth_detail,reprojection_px=error,depth_delta_m=delta,reason=reason,
                              approximate_pose=error is not None and error > args.max_reprojection,
                              corners_px=d['corners'].tolist() if d else None)
                if output_mode:
                    record['depth_source'] = depth_source
                if localization is not None:
                    localization.decorate(mid,now,pose,track,observation,record)
                    if compare_this:
                        localization.comparison_sample(sample,record)
                records.append(record)
                if display is not None and d:
                    corners = np.rint(d['corners']).astype(np.int32)
                    cv2.polylines(display,[corners],True,(0,220,0) if verified else (0,180,255),2)
                    label = 'CAM ONLY' if position is None and camera_position is not None else state
                    cv2.putText(display,f'{mid} READ | {label}',tuple(corners[0]),0,.45,(255,255,255),1)
                    draw_front(display,d['corners'],front_offsets.get(mid,0.),
                               observation.world_marker_rotation if observation is not None else None,
                               flight_frame.yaw_deg() if flight_frame is not None else None)
            elapsed = time.monotonic()-now
            event = dict(timestamp_unix_s=unix,capture_monotonic_s=now,frame=frame,world_valid=pose is not None,
                         frame_id=(f'floor_aruco_{args.reference_id}' if args.calibration_mode == 'marker'
                                   else 'startup_floor_fixed_mount'),calibration=world.state,
                         reference_mode=args.calibration_mode,
                         fixed_mount_assumed=args.calibration_mode == 'floor',
                         calibration_detail=calibration_detail,decoded_ids=sorted(found),
                         floor=plane,processing_age_s=elapsed,camera_frame_gap=camera_gap,
                         mailbox_drops=dropped,drones=records)
            if sample is not None:
                if localization is not None:
                    sample.update(camera_frame_gap=camera_gap, mailbox_drops=dropped)
                event['kalman_comparison'] = sample
                comparison.record(sample)
            if output_mode:
                event['output_mode'] = output_mode
            if localization is not None:
                localization.stamp(event,rgb_timestamp,str(rgb_domain))
            outgoing.put((display,event))
            states = tuple((r['id'],r['status'],r['reason'],r['measurement_source'],r['depth_detail'],
                            r.get('pose_quality'),r.get('filter_reset')) for r in records)
            if now-last_log >= 1 or states != previous_tracks:
                log.info('telemetry %s',event)
                previous_tracks = states
                last_log = now
            if args.csv_hz is not None and (args.csv_hz==0 or now-last_csv>=1/args.csv_hz):
                keys = ('id','status','verified','position_m','marker_height_m','camera_depth_m',
                        'velocity_m_s','age_s','sigma_m','reprojection_px','depth_delta_m','reason',
                        'measurement_source','depth_confirmed','depth_detail',
                        'center_depth_m','corner_avg_depth_m')
                extra_fields = localization.csv_fields if localization is not None else ()
                log.info('measurement frame=%s',frame,extra={'measurement_rows':[
                    [now,frame,pose is not None]+[r[key] for key in keys]
                    + ([r['depth_source'],elapsed*1000] if output_mode else [])
                    + [r.get(key) for key in extra_fields] for r in records]})
                last_csv = now
        except Exception:
            log.exception('processing failed frame sequence=%s',seq)
            outgoing.put(None)


# 2026-12-04 (tag uptime, on request): tracker uptime on the console line and the window. It stops publishing to ROS after
# ~23-30 min, so past UPTIME_WARN_S it says RESTART TRACKER.
UPTIME_WARN_S = 20 * 60


class FlightFrame:
    """2026-12-04 (tag flightaxes): the FLIGHT system's x/y for the DISPLAY only. hardware.yaml camera.mount_x_m / mount_y_m /
    mount_yaw_deg is the same transform d455_bridge_node applies to the published (tracker-frame) points, so the yellow axes
    and the per-drone XYZ in the window match what the drones fly in. Re-read when the file changes (the tape calibration
    rewrites it a few seconds after the tracker starts). Published data is NOT changed (no double rotation in the bridge)."""

    def __init__(self, path):
        self.path, self.mtime, self.mount, self.checked = path, None, None, -1e9

    def get(self):
        now = time.monotonic()
        if not self.path or now - self.checked < 1.0:
            return self.mount
        self.checked = now
        try:
            mtime = os.path.getmtime(self.path)
            if mtime != self.mtime:
                import yaml
                cam = (yaml.safe_load(open(self.path)) or {}).get('camera', {}) or {}
                self.mount = (float(cam.get('mount_x_m', 0.)), float(cam.get('mount_y_m', 0.)),
                              math.radians(float(cam.get('mount_yaw_deg', 0.))))
                self.mtime = mtime
        except Exception:      # file missing / mid-write: keep the last good mount
            pass
        return self.mount

    def point(self, p):
        m = self.get()
        if m is None or p is None:
            return None
        c, s = math.cos(m[2]), math.sin(m[2])
        return [c*p[0]-s*p[1]+m[0], s*p[0]+c*p[1]+m[1], p[2]]

    def vector(self, v):
        m = self.get()
        if m is None or v is None:
            return None
        c, s = math.cos(m[2]), math.sin(m[2])
        return [c*v[0]-s*v[1], s*v[0]+c*v[1], v[2]]

    def yaw_deg(self):
        """Add to a tracker-frame heading to get the flight-frame heading (deg)."""
        m = self.get()
        return None if m is None else math.degrees(m[2])

    def to_tracker(self, p):
        """Flight-frame point -> tracker floor frame (inverse of point())."""
        m = self.get()
        if m is None or p is None:
            return None
        c, s = math.cos(m[2]), math.sin(m[2])
        dx, dy = p[0]-m[0], p[1]-m[1]
        return [c*dx+s*dy, -s*dx+c*dy, p[2] if len(p) > 2 else 0.]

    def axes_in_tracker(self, length=.25):
        """Flight origin, flight +X tip, flight +Y tip as tracker-floor points (for drawing)."""
        m = self.get()
        if m is None:
            return None
        c, s = math.cos(m[2]), math.sin(m[2])
        r = np.array([[c, -s], [s, c]])
        o = r.T @ (-np.array(m[:2]))
        ex, ey = r.T @ np.array([1., 0.]), r.T @ np.array([0., 1.])
        return np.array([[*o, 0.], [*(o+length*ex), 0.], [*(o+length*ey), 0.]])


class PlacementGuide:
    """2026-12-04 (tag guide, on request): where to place the drones before take-off, drawn on the floor in the window.
    LINE slots (violet) and CIRCLE slots (blue) come from mission.yaml with the planner's own rules (planner/geometry.py
    line_slots / circle_slots / min_circle_radius + AUTO_RADIUS_PAD_M; formula copied: the tracker venv cannot import
    scipy), for len(--ids) drones, in the FLIGHT frame (tape-centre origin) -> FlightFrame.to_tracker -> camera pixels.
    Re-read when mission.yaml changes (spacing / centre / radius edits move the marks). Display only."""

    LINE_BGR = (255, 0, 255)       # violet / magenta: not used elsewhere in the window
    CIRCLE_BGR = (255, 0, 0)       # blue
    AUTO_RADIUS_PAD_M = 0.03       # planner/geometry.py

    def __init__(self, path, n):
        self.path, self.n, self.mtime, self.checked, self.slots = path, int(n), None, -1e9, None

    @staticmethod
    def line_slots(center, angle, n, spacing):
        off = (np.arange(n) - (n - 1) / 2.0) * spacing
        return np.stack([center[0] + off*np.cos(angle), center[1] + off*np.sin(angle)], axis=-1)

    @staticmethod
    def circle_slots(center, angle, n, radius):
        th = angle + 2*np.pi*np.arange(n)/n
        return np.stack([center[0] + radius*np.cos(th), center[1] + radius*np.sin(th)], axis=-1)

    def get(self):
        now = time.monotonic()
        if not self.path or now - self.checked < 1.0:
            return self.slots
        self.checked = now
        try:
            mtime = os.path.getmtime(self.path)
            if mtime == self.mtime:
                return self.slots
            pkg = os.path.dirname(os.path.dirname(os.path.abspath(self.path)))       # .../src/swarm_v4
            if pkg not in sys.path:
                sys.path.insert(0, pkg)
            from swarm_v4 import params as swarm_params
            p = swarm_params.load_params(self.path)
            kw = swarm_params.mission_planner_kwargs(p)
            spacing = float(kw['nominal_spacing'])
            ang = math.radians(float(kw.get('line_angle_deg') or 0.0))
            lc = [float(v) for v in (kw.get('line_center_xy') or (0.0, 0.0))]
            box = swarm_params.flight_box(p)
            cc = [float(v) for v in (kw.get('circle_center_xy') or (0.0, 0.0))]
            n = self.n
            chord_r = spacing / 2 if n < 2 else spacing / (2*math.sin(math.pi/n))
            radius = max(chord_r + self.AUTO_RADIUS_PAD_M, float(kw.get('min_circle_radius_m') or 0.0))
            self.slots = dict(line=self.line_slots(lc, ang, n, spacing), circle=self.circle_slots(cc, 0.0, n, radius),
                              radius=radius, circle_center=cc, spacing=spacing, line_center=lc, box=box)
            self.mtime = mtime
        except Exception:
            pass
        return self.slots

    def draw(self, display, pose, intrinsics, flight):
        g = self.get()
        if g is None or flight is None or flight.get() is None:
            return

        def px(xy):
            t = flight.to_tracker([float(xy[0]), float(xy[1]), 0.])
            cam = np.asarray(t) @ pose.rotation.T + pose.translation
            if cam[2] <= 0:
                return None
            return tuple(int(round(v)) for v in rs.rs2_project_point_to_pixel(intrinsics, cam.tolist()))

        ring = [px([g['circle_center'][0] + g['radius']*math.cos(a), g['circle_center'][1] + g['radius']*math.sin(a)])
                for a in np.linspace(0, 2*math.pi, 73)]
        ring = [q for q in ring if q is not None]
        if len(ring) > 2:
            cv2.polylines(display, [np.array(ring, np.int32)], True, self.CIRCLE_BGR, 1, cv2.LINE_AA)
        line_px = [px(q) for q in g['line']]
        if all(q is not None for q in line_px) and len(line_px) > 1:
            cv2.line(display, line_px[0], line_px[-1], self.LINE_BGR, 1, cv2.LINE_AA)
        for kind, colour, tag in (('circle', self.CIRCLE_BGR, 'C'), ('line', self.LINE_BGR, 'L')):
            for i, xy in enumerate(g[kind]):
                q = px(xy)
                if q is None:
                    continue
                cv2.circle(display, q, 4, colour, -1, cv2.LINE_AA)
                cv2.circle(display, q, 13, colour, 2, cv2.LINE_AA)
                cv2.putText(display, f'{tag}{i+1} {xy[0]:+.2f},{xy[1]:+.2f}', (q[0]+15, q[1]-6 if kind == 'line' else q[1]+16),
                            0, .4, colour, 1, cv2.LINE_AA)
        cv2.putText(display, f"PLACE: LINE (violet) spacing {g['spacing']:.2f} m  |  CIRCLE (blue) r {g['radius']:.2f} m",
                    (10, display.shape[0]-12), 0, .5, (255, 0, 255), 1, cv2.LINE_AA)


def uptime_text(seconds):
    m, s = divmod(int(max(0.0, seconds)), 60)
    h, m = divmod(m, 60)
    up = f'up {h}:{m:02d}:{s:02d}' if h else f'up {m:02d}:{s:02d}'
    return up + (' RESTART TRACKER' if seconds >= UPTIME_WARN_S else '')


def panel(image, event, health, drops, processing_fps, flight=None):
    if image is None:
        image = np.zeros((480,640,3),np.uint8)
    lines = [health, f'Processing {processing_fps:.1f} FPS | Diagnostic drops {drops}']
    if event:
        output_mode = event.get('output_mode')
        if output_mode:
            lines[1] = f'{output_mode.upper()} | {lines[1]}'
        age = time.monotonic()-event['capture_monotonic_s']
        floor = event['floor']
        height = f"{floor['height_m']:.2f}m" if floor else '--'
        lines.append(f"{event['calibration']} | floor height {height} | age {age*1000:.0f}ms")
        lines.append(f"Mailbox drops {event['mailbox_drops']} | latest camera frame gap {event['camera_frame_gap']}")
        lines.append(event.get('calibration_detail',''))
        lines.append(f"Decoded IDs {event.get('decoded_ids',[])}")
        for r in event['drones']:
            xyz = r['position_m'] if output_mode or not r.get('verified') else r.get('measured_position_m')
            camera_xyz = r.get('camera_position_m')
            coords = 'XYZ'
            if flight is not None and xyz is not None and flight.point(xyz) is not None:
                xyz, coords = flight.point(xyz), 'FLIGHT XYZ'          # tag flightaxes
            if xyz is None and camera_xyz is not None:
                xyz = camera_xyz
                coords = 'CAM XYZ'
            value = ' '.join(f'{v:+.2f}' for v in xyz) if xyz is not None else ('--' if event['world_valid'] else 'INVALID')
            visual = 'READ' if r.get('decoded') else 'UNSEEN'
            state = 'CAM ONLY' if coords == 'CAM XYZ' else r['status']
            age_ms = '--' if r['age_s'] is None else str(round(r['age_s']*1000))
            velocity = r['velocity_m_s']
            if flight is not None and coords == 'FLIGHT XYZ' and velocity is not None:
                velocity = flight.vector(velocity)          # tag flightaxes
            speed = ' | V ' + ' '.join(f'{v:+.1f}' for v in velocity) if velocity is not None else ''
            lines.append(f"ID {r['id']} {visual} {state} | {coords} {value} | {age_ms}ms{speed}")
            def short(v):
                return '--' if v is None else f'{v:.2f}'
            if output_mode:
                depth_text = f"{r['depth_source']} {short(r['camera_depth_m'])}" if r['depth_source'] else '--'
            else:
                depth_readings = []
                for key, label in [('center_depth_m','C'),('corner_avg_depth_m','Avg')]:
                    if r.get(key) is not None:
                        depth_readings.append(f"{label} {short(r[key])}")
                if not depth_readings and r['camera_depth_m'] is not None:
                    label = 'Probe' if r.get('depth_detail') == 'depth confirmed' else 'Unconfirmed'
                    depth_readings.append(f"{label} {short(r['camera_depth_m'])}")
                depth_text = ' / '.join(depth_readings) or '--'
            source = r.get('measurement_source')
            detail = source or (r.get('reason') if r.get('decoded') else None) or ''
            if source and r.get('approximate_pose'):
                detail = f"{source} approx {r['reprojection_px']:.1f}px"
            if source == 'RGB pose' and r.get('depth_detail') == 'depth/pose disagree':
                detail += ' (depth disagrees)'
            lines.append(f"  H {short(r['marker_height_m'])} | Depth {depth_text} | {detail}")
    else:
        lines.append('NO FRESH CAMERA FRAME / WORLD XYZ INVALID')
    footer = np.zeros((368,image.shape[1],3),np.uint8)
    for i,line in enumerate(lines):
        cv2.putText(footer,line,(8,19+i*24),cv2.FONT_HERSHEY_SIMPLEX,.48,(230,230,230),1)
    return np.vstack((image,footer))


def parse_args(argv, *, output_mode=None, extend_parser=None):
    p = argparse.ArgumentParser(description=__doc__)
    if output_mode is None:
        p.add_argument('--output-mode',choices=['raw','kalman'],
                       help='Output fresh-only raw or Kalman-filtered floor XYZ and depth')
    else:
        p.set_defaults(output_mode=output_mode)
    p.add_argument('--ids',nargs=4,type=int,default=[0,1,2,3])
    p.add_argument('--dictionary',default='DICT_4X4_50')
    p.add_argument('--mission-config',default='',
                   help='mission.yaml: draw the LINE (violet) and CIRCLE (blue) start spots on the floor (needs '
                        '--flight-frame-config); re-read when the file changes')
    p.add_argument('--flight-frame-config',default='',
                   help='hardware.yaml: show the yellow axes and drone XYZ in the flight frame (camera.mount_x/y/yaw); '
                        'display only, published data unchanged')
    p.add_argument('--tiny-cells',action='store_true',
                   help='Decode 10-14 px tags better: 8 px per cell, read cell centres (30 %% margins)')
    p.add_argument('--corner-refine',choices=['none','subpix'],default='none',
                   help='Marker corner refinement: none (whole-pixel, old default) or subpix (sub-pixel)')
    p.add_argument('--marker-sizes',nargs=4,type=float,default=[.08]*4)
    p.add_argument('--require-depth',action='store_true',
                   help='Reject RGB marker poses without agreeing depth')
    p.add_argument('--marker-offset',nargs=3,type=float,default=[0,0,0])
    p.add_argument('--calibration-mode',choices=['floor','marker'],default='floor',
                   help='floor: automatic depth calibration with fixed mount; marker: fixed floor tag')
    p.add_argument('--calibration-seconds',type=float,default=8)
    p.add_argument('--floor-motion-deg',type=float,default=1.)
    p.add_argument('--floor-motion-m',type=float,default=.04)
    p.add_argument('--reference-id',type=int,default=10)
    p.add_argument('--floor-height-hint',type=float,
                   help='Approximate camera height in metres for identifying a partially visible floor')
    p.add_argument('--reference-size',type=float,default=.30)
    p.add_argument('--camera-source',default='usb',   # tag netcam: second, separate camera pipeline
                   help='usb (default: the D455 on this PC) | listen:PORT (d455_stream_server.py --push connects '
                        'here, e.g. inside Docker) | http://HOST:PORT (pull from d455_stream_server.py)')
    p.add_argument('--fps',type=int,choices=[15,30,60],default=30)
    p.add_argument('--long-range',action='store_true',
                   help='Request 1280x720 at 30 FPS, tune small-marker detection and upscale recovery')
    p.add_argument('--rgb-exposure',type=float,
                   help='Manual RGB exposure in SDK units (not depth microseconds); omit for auto')
    p.add_argument('--rgb-gain',type=float,help='Manual RGB gain; requires --rgb-exposure')
    p.add_argument('--quad-track',action='store_true',
                   help='When a recently seen tag does not decode, follow its black square near the prediction '
                        '(cells checked against the ID; geometry-only for --quad-blur-seconds after a verified fix)')
    p.add_argument('--quad-blur-seconds',type=float,default=.4,
                   help='How long after a verified fix a too-blurred square is accepted on geometry alone')
    p.add_argument('--front-offset',action='append',nargs=2,type=float,metavar=('ID','DEG'),default=[],
                   help='Drone nose direction relative to the tag top edge, CCW seen from above (hardware.yaml '
                        'marker_yaw_offset_deg); drawn as the red FRONT arrow. Default 0 for every ID')
    p.add_argument('--headless',action='store_true')
    p.add_argument('--seconds',type=float,default=0,help='Optional finite diagnostic run')
    p.add_argument('--log-dir',type=Path,default=Path('logs'))
    p.add_argument('--csv-hz',type=float,help='Enable CSV, 0 logs every processed frame')
    p.add_argument('--compare-id',type=int,help='Show raw and Kalman XYZ/depth for this marker ID')
    p.add_argument('--compare-seconds',type=float,default=10.,help='Duration of each comparison trial (5–120 s)')
    p.add_argument('--compare-depth-source',choices=['center','corners'],default='center',
                   help='Use the same confirmed depth source throughout the trial')
    p.add_argument('--compare-depth-sigma',type=float,default=.02,
                   help='Depth Kalman measurement noise setting in metres')
    p.add_argument('--truth-xyz',type=float,nargs=3,metavar=('X','Y','Z'),
                   help='Independently measured stationary marker XYZ in the tracker floor frame (metres)')
    p.add_argument('--truth-depth',type=float,help='Independently measured stationary axial depth (metres)')
    p.add_argument('--log-mb',type=int,default=8)
    p.add_argument('--log-backups',type=int,default=3)
    p.add_argument('--log-level',choices=['DEBUG','INFO','WARNING'],default='INFO')
    for name,default in dict(min_height=.3,max_height=6.,max_range=7.5,plane_residual=.025,
                             max_reprojection=2.,depth_agreement=.15,stable_window=2.,
                             sample_history=12.,calibration_vibration_tolerance_deg=5.,
                             pose_shift=.08,relocalize_seconds=1.5,prediction_seconds=.20,
                             speed_limit=6.,stale_seconds=.25).items():
        p.add_argument('--'+name.replace('_','-'),type=float,default=default)
    p.add_argument('--full-every',type=int,default=5)
    p.add_argument('--min-samples',type=int,default=15)
    p.add_argument('--min-floor-points',type=int,default=60)
    # 2026-12-05 (tag dashboard3_111346): opt-in read-only browser video (preview_stream.py); default off
    from preview_stream import add_arguments as add_preview_arguments
    add_preview_arguments(p)
    if extend_parser is not None:
        extend_parser(p)
    a = p.parse_args(argv)
    if a.output_mode and a.compare_id is not None:
        p.error('Use d455f_aruco_swarm.py without --output-mode for the side-by-side --compare-id mode')
    if a.floor_height_hint is not None and not a.min_height <= a.floor_height_hint <= a.max_height:
        p.error('--floor-height-hint must be within the configured floor height range')
    if a.rgb_gain is not None and a.rgb_exposure is None:
        p.error('--rgb-gain requires --rgb-exposure')
    if a.rgb_exposure is not None and a.rgb_exposure <= 0:
        p.error('--rgb-exposure must be positive')
    ids = a.ids+[a.reference_id]
    if len(set(ids)) != 5 or min(ids)<0 or max(ids)>=len(dictionary_for(a.dictionary).bytesList):
        p.error('Drone IDs and reference ID must be distinct IDs in the selected dictionary')
    if a.compare_id is not None and a.compare_id not in a.ids:
        p.error('--compare-id must be one of --ids')
    if a.truth_xyz is not None and not np.isfinite(a.truth_xyz).all():
        p.error('--truth-xyz must contain finite coordinates')
    if (a.truth_xyz is not None or a.truth_depth is not None) and a.compare_id is None:
        p.error('Use --compare-id with --truth-xyz or --truth-depth')
    if (not 5 <= a.compare_seconds <= 120 or a.compare_depth_sigma <= 0
            or (a.truth_depth is not None and a.truth_depth <= 0)):
        p.error('Use a trial of 5–120 seconds, positive depth sigma, and positive reference depth')
    floats = [v for v in vars(a).values() if isinstance(v,float)]
    if (not np.isfinite(floats+a.marker_sizes+a.marker_offset).all() or min(floats)<0
            or min(a.marker_sizes)<=0 or a.reference_size<=0 or a.min_height>=a.max_height
            or a.full_every<1 or a.min_samples<3 or a.min_floor_points<3 or a.log_mb<1 or a.log_backups<1
            or a.calibration_seconds<2 or a.floor_motion_deg<=0 or a.floor_motion_m<=0
            or a.sample_history<=a.stable_window or a.stale_seconds<=0 or a.plane_residual<=0):
        p.error('Invalid size, timing, range, or calibration parameters')
    if not 0 <= a.preview_port <= 65535 or a.preview_fps <= 0 or not 64 <= a.preview_width <= 3840:
        p.error('--preview-port must be 0..65535 (0 = off), --preview-fps > 0, --preview-width 64..3840')
    return a


def main(argv=None, on_telemetry=None, *, output_mode=None):
    return run(parse_args(argv, output_mode=output_mode), on_telemetry)


def run(args, on_telemetry=None, *, localization=None):
    output_mode = args.output_mode
    if not args.headless and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('No desktop display. Use --headless.',file=sys.stderr)
        return 2
    cv2.setNumThreads(min(4, cv2.getNumberOfCPUs()) if args.long_range else 1)
    args.log_dir.mkdir(parents=True,exist_ok=True)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    mode_suffix = f'_{output_mode}' if output_mode else ''
    output = args.log_dir/f'aruco_swarm{mode_suffix}_{stamp}.log'
    handler = RotatingFileHandler(output,maxBytes=args.log_mb*1024**2,backupCount=args.log_backups)
    handler.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
    sinks = [handler]
    if args.csv_hz is not None:
        extra_fields = localization.csv_fields if localization is not None else ()
        sinks.append(MeasurementCSV(args.log_dir/f'drone_measurements{mode_suffix}_{stamp}.csv',
                                    output_mode,extra_fields))
    queue = Queue(maxsize=512)
    diagnostic = Diagnostics(queue)
    listener = LogListener(queue,*sinks)
    log = logging.getLogger('aruco_swarm')
    log.addHandler(diagnostic)
    log.setLevel(args.log_level)
    log.propagate = False
    incoming,outgoing,status = Latest(),Latest(),Latest()
    status.put('INITIALIZING')
    stop = Event()
    comparison = None
    if args.compare_id is not None:
        comparison = localization.make_comparison() if localization is not None else KalmanComparison(args)
    capture_fn = capture
    if getattr(args,'camera_source','usb') not in ('','usb'):   # tag netcam: frames from the network
        from network_source import capture_network as capture_fn
    workers = [Thread(target=capture_fn,args=(args,incoming,status,stop,log)),
               Thread(target=process,args=(args,incoming,outgoing,stop,log,comparison,localization))]
    window = 'D455f Raw vs Kalman' if comparison is not None else 'D455f RGB and numeric telemetry'
    if localization is not None and comparison is None:
        window = 'D455f ArUco drone localization'
    if output_mode:
        window += f' | {output_mode.upper()}'
    flight_frame = FlightFrame(args.flight_frame_config) if getattr(args,'flight_frame_config','') else None   # tag flightaxes
    started = time.monotonic()
    latest = 0
    tick = last_print = started
    count = 0
    fps = 0.
    delivered_valid = False
    last_video = None
    last_video_time = None
    headless_trial_started = False
    listener.start()
    preview = None
    try:
        if not args.headless:
            cv2.namedWindow(window,cv2.WINDOW_AUTOSIZE)
        log.info('startup Python=%s OpenCV=%s SDK=%s config=%s',sys.version,cv2.__version__,getattr(rs,'__version__','unknown'),vars(args))
        print(f'Diagnostics: {output}',file=sys.stderr)
        for worker in workers:
            worker.start()
        if args.preview_port:
            # opt-in read-only video: reads the mailboxes above in its own threads; this loop never waits for it
            from preview_stream import start_from_args
            preview = start_from_args(args,incoming,outgoing,status,log)
        while not args.seconds or time.monotonic()-started < args.seconds:
            seq, item = outgoing.get()
            _, health = status.get()
            now = time.monotonic()
            image,event = item if item else (None,None)
            if (not event or not health.startswith('LIVE') or
                    now-event['capture_monotonic_s']+event.get('capture_to_receipt_s',0.) > args.stale_seconds):
                event = None
                _, packet = incoming.get()
                if packet is not None:
                    receipt, _, camera_frames, _ = packet
                    rgb_frame = camera_frames.get_color_frame()
                    if rgb_frame and (last_video_time is None or receipt > last_video_time):
                        last_video = np.asanyarray(rgb_frame.get_data()).copy()
                        last_video_time = receipt
                image = last_video.copy() if last_video is not None else None
                if image is not None:
                    video_age = now-last_video_time
                    message = (f"STALE IMAGE {video_age:.1f}s" if video_age>args.stale_seconds
                               else "LIVE RGB | world telemetry unavailable")
                    cv2.putText(image,message,(10,25),0,.6,(0,180,255),2)
            elif image is not None:
                last_video = image
                last_video_time = event['capture_monotonic_s']
            if seq != latest:
                count += int(event is not None)
                latest = seq
                if on_telemetry and event:
                    on_telemetry(event)
                    delivered_valid = event['world_valid']
            if on_telemetry and delivered_valid and event is None:
                on_telemetry(dict(world_valid=False,calibration=health,
                                  drones=[dict(id=i,status='LOST',verified=False,position_m=None) for i in args.ids]))
                delivered_valid = False
            if now-tick>=1:
                fps = count/(now-tick)
                tick,count = now,0
            if now-last_print>=2:
                state = event['calibration'] if event else 'WORLD INVALID'
                detail = event.get('calibration_detail','') if event else ''
                print(f"{health} | {state} | {fps:.1f} processed FPS | {uptime_text(now-started)} | {detail}",file=sys.stderr)
                log.info('UI health=%s state=%s processed_fps=%.2f dropped_diagnostics=%d',health,state,fps,diagnostic.dropped)
                last_print = now
            if comparison is not None:
                comparison.finish(now)
                sample = event.get('kalman_comparison', {}) if event else {}
                comparable = sample.get('kalman_ready_ms') is not None
                if args.headless and not headless_trial_started and sample.get('kalman_x_m') is not None:
                    comparison.start('stationary', now)
                    headless_trial_started = True
            if not args.headless:
                if comparison is not None:
                    view = comparison.panel(image,event,f'{health} | {uptime_text(now-started)}',fps,now)
                elif localization is not None:
                    view = localization.panel(image,event,f'{health} | {uptime_text(now-started)}',fps,diagnostic.dropped,now,
                                              flight=flight_frame)
                else:
                    view = panel(image,event,f'{health} | {uptime_text(now-started)}',diagnostic.dropped,fps,
                                 flight=flight_frame)
                cv2.imshow(window,view)
                key = cv2.waitKey(10)&255
                if key in (27,ord('q')) or cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)<1:
                    break
                if comparison is not None and key in (ord('s'),ord('S'),ord('m'),ord('M')):
                    if comparable:
                        comparison.start('stationary' if key in (ord('s'),ord('S')) else 'step', time.monotonic())
                    else:
                        print('Show the selected marker until XYZ or the selected depth is valid.', flush=True)
            else:
                stop.wait(.01)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if preview is not None:
            preview.close()
        for worker in workers:
            if worker.ident is not None:
                worker.join()
        if comparison is not None:
            comparison.finish(time.monotonic(), exiting=True)
            if localization is not None:
                comparison.close()
        if not args.headless:
            cv2.destroyAllWindows()
        listener.stop()
        log.removeHandler(diagnostic)
        handler.handle(logging.LogRecord(log.name,logging.INFO,__file__,0,
                         'shutdown dropped_diagnostics=%d',(diagnostic.dropped,),None))
        for sink in sinks:
            sink.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
