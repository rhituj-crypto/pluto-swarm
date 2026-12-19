#!/usr/bin/env python3
"""Live D455 view with the tape-square centre, the point under the lens, the image centre and the flight origin.

Run it with the tracker STOPPED (the D455 can only be opened by one program), using the tracker venv's Python:

    d455f_aruco/d455f_aruco_ros2/.venv_jazzy/bin/python tools/show_centres.py      (from the repo root)

Marks on the picture:
    RED cross        centre of the tape square, white or black (--tape), from its diagonals
    GREEN X          point on the floor directly below the camera lens (from the depth floor fit)
    BLUE square      centre of the image (640, 360)
    MAGENTA circle   flight system origin (0, 0) with its +x / +y axes, from mount_x_m / mount_y_m / mount_yaw_deg
--write  measures 40 frames and writes those three values into the --config file (backup
         .bak_tapeorigin_HHMMSS) so the flight (0,0) is the tape centre and +x runs along the tape. Stop the tracker
         first, restart it afterwards. The tracker's frame: origin under the lens, x = image right, tilt removed by its
         own floor fit (swarm_world.plane_pose), so these three numbers are all that place it on the tape.
Keys: q / Esc quit, s save a PNG next to this script's working folder, p pause.
--once grabs ~2 s, prints the numbers, saves show_centres.png and exits (no window).
Tracker floor frame: +x = image right, +y = image up; flight frame = rotate by mount_yaw_deg, add mount_x/y.
"""
import argparse, json, os, time
import numpy as np, cv2, yaml
import pyrealsense2 as rs

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CFG = os.path.join(HERE, '..', 'src', 'swarm_v4', 'config', 'hardware.yaml')


def floor_plane(dep, K, step=6, iters=300, tol=0.02, seed=0):
    """Dominant floor plane (unit normal towards the floor, distance from the lens), RANSAC then least squares.
    RANSAC (like the tracker's own floor fit) so a person, chair or drone in view does not tilt the plane."""
    fx, fy, cx, cy = K
    H, W = dep.shape
    z = dep[::step, ::step]
    vv, uu = np.mgrid[0:H:step, 0:W:step]
    m = (z > 0.5) & (z < 6)
    if m.sum() < 500:
        return None
    P = np.stack([(uu[m] - cx) / fx * z[m], (vv[m] - cy) / fy * z[m], z[m]], 1)
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < 0.8:                      # the floor faces the camera within ~37 deg
            continue
        k = np.abs((P - a) @ n) < tol
        if k.sum() > best_n:
            best, best_n = k, int(k.sum())
    if best is None:
        return None
    keep = best
    for _ in range(3):
        Q = P[keep]
        c0 = Q.mean(0)
        n = np.linalg.svd(Q - c0, full_matrices=False)[2][2]
        n = n if n[2] > 0 else -n
        keep = np.abs((P - c0) @ n) < tol
    return n, float(c0 @ n)


def tape_mask(img, colour):
    """Tape pixels: WHITE = brighter than the local floor and unsaturated; BLACK = darker than the local floor."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    s = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)[..., 1]
    bg = cv2.medianBlur(g, 31).astype(np.int16)
    d = g.astype(np.int16) - bg
    m = ((d > 18) & (s < 70)) if colour == 'white' else ((d < -30) & (g < 90))
    return m.astype(np.uint8) * 255


def tape_square(img, colour='auto'):
    """Corners tl, tr, br, bl (pixels) of the tape square, white or black ('auto' tries white, then black)."""
    for c in (('white', 'black') if colour == 'auto' else (colour,)):
        C = tape_lines(tape_mask(img, c))
        if C is not None:
            return C, c
    return None, None


def tape_lines(white):
    """Fit the 4 sides of the tape square in a binary mask. Returns corners tl, tr, br, bl in pixels, or None."""
    g = white
    segs = cv2.HoughLinesP(white, 1, np.pi / 360, 80, minLineLength=150, maxLineGap=40)
    if segs is None:
        return None
    H, W = g.shape
    hor, ver = [], []
    for x1, y1, x2, y2 in segs[:, 0]:
        ang = abs(np.degrees(np.arctan2(y2 - y1, x2 - x1))) % 180
        (hor if ang < 20 or ang > 160 else ver if 70 < ang < 110 else []).append((x1, y1, x2, y2))
    if len(hor) < 2 or len(ver) < 2:
        return None
    wd = cv2.dilate(white, np.ones((7, 7), np.uint8)) > 0
    ys, xs = np.nonzero(white)

    def coverage(p, horizontal, lo, hi):
        a = np.arange(int(max(lo, 0)), int(min(hi, W if horizontal else H)))
        if len(a) < 20:
            return 0.0
        b = np.round(np.polyval(p, a)).astype(int)
        ok = (b >= 0) & (b < (H if horizontal else W))
        if ok.sum() < 20:
            return 0.0
        return float((wd[b[ok], a[ok]] if horizontal else wd[a[ok], b[ok]]).mean())

    def candidates(segs_, horizontal):
        """One robust line fit per cluster of Hough segments (clusters 25 px apart), sorted by position."""
        out = []
        for x1, y1, x2, y2 in sorted(segs_, key=lambda s_: -np.hypot(s_[2] - s_[0], s_[3] - s_[1])):
            pos = (y1 + y2) / 2 if horizontal else (x1 + x2) / 2
            if any(abs(pos - q) < 25 for q, _ in out):
                continue
            a, b = ((xs, ys) if horizontal else (ys, xs))
            a0, b0, a1, b1 = ((x1, y1, x2, y2) if horizontal else (y1, x1, y2, x2))
            slope = (b1 - b0) / (a1 - a0 + 1e-9)
            keep = np.abs(b - (b0 + slope * (a - a0))) < 10
            a, b = a[keep].astype(float), b[keep].astype(float)
            if len(a) < 50:
                continue
            for _ in range(4):
                p = np.polyfit(a, b, 1)
                r = b - np.polyval(p, a)
                k = np.abs(r) < max(3, 2.5 * np.std(r))
                a, b = a[k], b[k]
            out.append((pos, p))  # b = p[0]*a + p[1]
        return sorted(out, key=lambda q: q[0])

    hc, vc = candidates(hor, True), candidates(ver, False)

    def pick(cands, horizontal, lo, hi, thr, first):
        order = cands if first else cands[::-1]
        for _, p in order:
            if coverage(p, horizontal, lo, hi) >= thr:
                return p
        return None

    # pass 1: span = middle 80 % of the image; pass 2: span = between the sides found in pass 1
    top, bot = pick(hc, True, .1 * W, .9 * W, .35, True), pick(hc, True, .1 * W, .9 * W, .35, False)
    left, right = pick(vc, False, .1 * H, .9 * H, .35, True), pick(vc, False, .1 * H, .9 * H, .35, False)
    if any(l is None for l in (top, bot, left, right)):
        return None
    for _ in range(2):
        xl, xr = left[1] + left[0] * H / 2, right[1] + right[0] * H / 2
        yt, yb = top[1] + top[0] * W / 2, bot[1] + bot[0] * W / 2
        top = pick(hc, True, xl + 20, xr - 20, .6, True)
        bot = pick(hc, True, xl + 20, xr - 20, .6, False)
        left = pick(vc, False, yt + 20, yb - 20, .6, True)
        right = pick(vc, False, yt + 20, yb - 20, .6, False)
        if any(l is None for l in (top, bot, left, right)):
            return None

    def inter(h, v):  # y = h0*x + h1 ; x = v0*y + v1
        y = (h[1] + h[0] * v[1]) / (1 - h[0] * v[0])
        return np.array([v[0] * y + v[1], y])
    C = np.array([inter(top, left), inter(top, right), inter(bot, right), inter(bot, left)])
    w = np.linalg.norm(C[1] - C[0])
    return C if w > 0.2 * W else None


def diag_centre(C):
    tl, tr, br, bl = C
    A = np.array([br - tl, -(bl - tr)]).T
    t = np.linalg.solve(A, tr - tl)
    return tl + t[0] * (br - tl)


def write_mount(paths, mx, my, yaw, note):
    """Replace camera.mount_x_m / mount_y_m / mount_yaw_deg values in each yaml (text edit, comments kept elsewhere)."""
    import re, shutil
    tag = time.strftime('%H%M%S')
    for p in paths:
        shutil.copy2(p, f'{p}.bak_tapeorigin_{tag}')
        t = open(p).read()
        for key, val in (('mount_x_m', mx), ('mount_y_m', my), ('mount_yaw_deg', yaw)):
            t, n = re.subn(rf'^(\s*{key}:\s*)[-+0-9.eE]+[^\n]*$', lambda m: f'{m.group(1)}{val:.3f}   # {note}', t,
                           count=1, flags=re.M)
            if n != 1:
                raise SystemExit(f'{p}: {key} not found, nothing written for this file')
        open(p, 'w').write(t)
        print('  wrote', p)


def tape_in_floor_frame(corners_px, K, up, height):
    """Tape centre (m), rotation (rad) and sides (m) in a floor frame built EXACTLY like the tracker's
    (swarm_world.plane_pose): up = floor normal pointing to the camera (camera optical axes), origin = foot of the
    perpendicular from the lens, x = image-right projected on the floor, y = up x right (= image up)."""
    fx, fy, cx, cy = K
    up = np.asarray(up, float); up /= np.linalg.norm(up)
    right = np.array([1., 0, 0]) - up[0] * up; right /= np.linalg.norm(right)
    R = np.column_stack((right, np.cross(up, right), up))
    T = -height * up

    def floor_xy(u, v):
        r = np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
        P = r * (T @ up) / (r @ up)
        return (R.T @ (P - T))[:2]
    F = [floor_xy(*c) for c in corners_px]                       # tl, tr, br, bl
    tl, tr, br, bl = [np.asarray(c, float) for c in corners_px]
    A = np.array([br - tl, -(bl - tr)]).T
    dg = tl + np.linalg.solve(A, tr - tl)[0] * (br - tl)           # centre = crossing of the diagonals (pixels)
    tc = floor_xy(*dg)
    angs = [np.arctan2(*(F[1] - F[0])[::-1]), np.arctan2(*(F[2] - F[3])[::-1]),
            np.arctan2(*(F[0] - F[3])[::-1]) - np.pi / 2, np.arctan2(*(F[1] - F[2])[::-1]) - np.pi / 2]
    rot = float(np.arctan2(np.mean(np.sin(angs)), np.mean(np.cos(angs))))
    sides = np.array([np.linalg.norm(F[i] - F[(i + 1) % 4]) for i in range(4)])
    return tc, rot, sides


def update_mount(args, corners_px, K, up, height, colour, source):
    """Write mount_x_m / mount_y_m / mount_yaw_deg (in the --config file) so the flight (0,0) is the
    tape centre and +x runs along the tape, unless that moves the origin less than --min-change-cm/-deg."""
    tc, rot, side = tape_in_floor_frame(corners_px, K, up, height)
    if np.ptp(side) > 0.10:
        print(f'tape sides {side.round(3)} m differ by > 10 cm: wrong lines? nothing written.')
        raise SystemExit(3)
    cam = (yaml.safe_load(open(args.config)) or {}).get('camera', {})
    mx, my = float(cam.get('mount_x_m', 0.0)), float(cam.get('mount_y_m', 0.0))
    yaw = np.radians(float(cam.get('mount_yaw_deg', 0.0)))
    # 2026-12-04 (tag axisturn): camera.world_axis_turn_deg turns the flight frame by a fixed angle on top of the tape
    # alignment (the square tape only fixes the axes modulo 90 deg). 90 = world +y along the camera's long image side.
    yaw_new = -rot + np.radians(float(cam.get('world_axis_turn_deg', 0.0)))
    Rn = np.array([[np.cos(yaw_new), -np.sin(yaw_new)], [np.sin(yaw_new), np.cos(yaw_new)]])
    Ro = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    off = -Rn @ tc
    print(f'[{source}] camera {height:.3f} m, axis {np.degrees(np.arccos(abs(up[2]) / np.linalg.norm(up))):.2f} deg from vertical; '
          f'{colour} tape centre {tc[0]*100:+.1f}, {tc[1]*100:+.1f} cm from under-lens, turned {np.degrees(rot):+.2f} deg, '
          f'sides {side.round(3)} m')
    print(f'new: mount_x_m {off[0]:+.3f}  mount_y_m {off[1]:+.3f}  mount_yaw_deg {np.degrees(yaw_new):+.3f}'
          f'   (was {mx:+.3f} {my:+.3f} {np.degrees(yaw):+.3f})')
    old_origin = Ro.T @ (-np.array([mx, my]))                       # old flight (0,0) in the floor frame
    moved = np.linalg.norm(Rn @ old_origin + off)
    dyaw = abs((np.degrees(yaw_new - yaw) + 180) % 360 - 180)
    if moved * 100 < args.min_change_cm and dyaw < args.min_change_deg:
        print(f'ALREADY ALIGNED: the old flight (0,0) is {moved*100:.1f} cm / {dyaw:.2f} deg from the tape centre '
              f'(limits {args.min_change_cm} cm / {args.min_change_deg} deg); yaml files not changed.')
        return False
    print(f'flight (0,0) moves {moved*100:.1f} cm, yaw {dyaw:.2f} deg -> writing')
    turn = float(cam.get('world_axis_turn_deg', 0.0))
    note = (f'{time.strftime("%Y-%m-%d %H:%M")} show_centres.py ({source}): flight (0,0) = {colour} tape centre, '
            + (f'+x along the tape turned {turn:+g} deg (world_axis_turn_deg)' if turn else '+x along the tape'))
    write_mount([os.path.abspath(args.config)],
                off[0], off[1], np.degrees(yaw_new), note)
    return True


def tracker_floor(log_dir, after, wait_s):
    """Wait for the tracker started after `after` (unix s) to save its floor; return (up, height, log file)."""
    import ast, glob
    t_end = time.time() + wait_s
    while time.time() < t_end:
        logs = [f for f in glob.glob(os.path.join(log_dir, 'aruco_swarm*_*.log')) if os.path.getmtime(f) >= after - 1
                and os.path.getctime(f) >= after - 5]
        for f in sorted(logs, key=os.path.getctime, reverse=True)[:1]:
            with open(f, errors='replace') as fh:
                for line in fh:
                    if "'world_valid': True" not in line or "'floor'" not in line:
                        continue
                    try:
                        ev = ast.literal_eval(line[line.index('{'):].strip())
                    except (ValueError, SyntaxError):
                        continue
                    fl = ev.get('floor') or {}
                    if fl.get('normal') and fl.get('height_m') and 'Floor saved' in str(ev.get('calibration_detail', '')):
                        return np.array(fl['normal'], float), float(fl['height_m']), f
        time.sleep(1.0)
    return None


def from_tracker(args):
    m = json.load(open(args.from_tracker))
    print(f'waiting up to {args.wait_s:g} s for the tracker floor calibration (log folder {args.tracker_log_dir}) ...',
          flush=True)
    got = tracker_floor(args.tracker_log_dir, m['t_unix'], args.wait_s)
    if got is None:
        print('!!! TAPE ORIGIN NOT SET: no "Floor saved" from the tracker in time; previous mount values kept !!!')
        raise SystemExit(3)
    up, height, f = got
    own = m.get('own_floor') or {}
    if own:
        tc_own, _, _ = tape_in_floor_frame(m['corners_px'], m['K'], own['up'], own['height_m'])
        tc_trk, _, _ = tape_in_floor_frame(m['corners_px'], m['K'], up, height)
        print(f'(tracker floor vs this script\'s floor fit: tape centre differs {np.linalg.norm(tc_own - tc_trk)*100:.1f} cm)')
    update_mount(args, np.array(m['corners_px']), m['K'], up, height, m.get('colour', '?'),
                 f'tracker floor {os.path.basename(f)}')
    print('=== TAPE ORIGIN SET: flight (0,0) = tape centre for this tracker run. You can launch the mission now. ===',
          flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=DEFAULT_CFG, help='hardware.yaml with camera mount_x_m / mount_y_m / mount_yaw_deg')
    ap.add_argument('--tape', default='auto', choices=('auto', 'white', 'black'), help='colour of the marked square')
    ap.add_argument('--once', action='store_true', help='measure, print, save show_centres.png and exit')
    ap.add_argument('--write', action='store_true',
                    help='average 40 frames and write mount_x_m / mount_y_m / mount_yaw_deg so that the flight (0,0) is '
                         'the tape centre and +x runs along the tape, into the --config file '
                         '(backed up as .bak_tapeorigin_HHMMSS)')
    ap.add_argument('--min-change-cm', type=float, default=0.5,
                    help='--write: leave the yaml files alone if the origin moves less than this (default 0.5 cm)')
    ap.add_argument('--min-change-deg', type=float, default=0.2,
                    help='--write: ... and the yaw changes less than this (default 0.2 deg)')
    ap.add_argument('--record-dir', default=os.path.expanduser('~/swarm_hw_logs/tape_cal'),
                    help='--write: save a picture of each check here')
    ap.add_argument('--measure-only', metavar='JSON',
                    help='with --write: only measure the tape corners (camera free) and save them to JSON')
    ap.add_argument('--from-tracker', metavar='JSON',
                    help='no camera: wait for the tracker to save its floor (its log), then place the flight (0,0) on '
                         'the tape centre measured by --measure-only, in the tracker\'s own floor frame')
    ap.add_argument('--tracker-log-dir', default='logs', help='--from-tracker: the tracker\'s log folder (its cwd/logs)')
    ap.add_argument('--wait-s', type=float, default=120.0, help='--from-tracker: give up after this long')
    args = ap.parse_args()
    if args.from_tracker:
        return from_tracker(args)
    if args.measure_only:
        args.write = True
    cam = (yaml.safe_load(open(args.config)) or {}).get('camera', {})
    mx, my = float(cam.get('mount_x_m', 0.0)), float(cam.get('mount_y_m', 0.0))
    yaw = np.radians(float(cam.get('mount_yaw_deg', 0.0)))

    pipe, cfg = rs.pipeline(), rs.config()
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 15)
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 15)
    try:
        prof = pipe.start(cfg)
    except RuntimeError as ex:
        raise SystemExit(f'Cannot open the D455 ({ex}). Is the tracker still running? Stop it first.')
    align = rs.align(rs.stream.color)
    scale = prof.get_device().first_depth_sensor().get_depth_scale()
    intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    K = (intr.fx, intr.fy, intr.ppx, intr.ppy)
    fx, fy, cx, cy = K
    plane, corners, depths, samples = None, None, [], []
    t_plane, paused, frames, t0 = 0.0, False, 0, time.time()
    gui = not (args.once or args.write)
    if gui:
        cv2.namedWindow('centres', cv2.WINDOW_NORMAL)
    try:
        while True:
            fs = align.process(pipe.wait_for_frames())
            img = np.asanyarray(fs.get_color_frame().get_data()).copy()
            dep = np.asanyarray(fs.get_depth_frame().get_data()).astype(np.float32) * scale
            frames += 1
            if frames < 15:
                continue
            depths.append(dep)
            depths = depths[-8:]
            if time.time() - t_plane > 1.0 and len(depths) >= 4:
                plane = floor_plane(np.median(np.stack(depths), 0), K) or plane
                t_plane = time.time()
            C, colour = tape_square(img, args.tape)
            if C is not None:
                corners = C if corners is None or args.write else 0.7 * corners + 0.3 * C
            vis = img.copy()
            H, W = img.shape[:2]
            lines = []
            cv2.drawMarker(vis, (W // 2, H // 2), (255, 0, 0), cv2.MARKER_SQUARE, 26, 2)
            if plane is not None:
                n, D = plane
                # same floor frame as the tracker (swarm_world.plane_pose): origin under the lens, x = image right
                nad = n * D
                ex = np.array([1., 0, 0]) - n * n[0]; ex /= np.linalg.norm(ex)
                ey = np.cross(n, ex); ey = ey if ey @ np.array([0, -1, 0]) > 0 else -ey
                to3 = lambda u, v: (lambda r: r * D / (r @ n))(np.array([(u - cx) / fx, (v - cy) / fy, 1.0]))
                to2 = lambda P: np.array([(P - nad) @ ex, (P - nad) @ ey])
                from2 = lambda q: nad + ex * q[0] + ey * q[1]
                topx = lambda P: (int(round(fx * P[0] / P[2] + cx)), int(round(fy * P[1] / P[2] + cy)))
                Rw = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])   # tracker -> flight
                to_world = lambda q: Rw @ q + np.array([mx, my])
                from_world = lambda w: Rw.T @ (np.asarray(w) - np.array([mx, my]))
                cv2.drawMarker(vis, topx(nad), (0, 200, 0), cv2.MARKER_TILTED_CROSS, 50, 3)
                o = topx(from2(from_world([0, 0])))
                cv2.circle(vis, o, 14, (255, 0, 255), 3)
                cv2.arrowedLine(vis, o, topx(from2(from_world([0.5, 0]))), (255, 0, 255), 2, tipLength=.15)
                cv2.arrowedLine(vis, o, topx(from2(from_world([0, 0.5]))), (255, 0, 255), 2, tipLength=.15)
                cv2.putText(vis, '+x', topx(from2(from_world([0.58, 0]))), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 0, 255), 2)
                cv2.putText(vis, '+y', topx(from2(from_world([0, 0.58]))), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 0, 255), 2)
                lines.append(f'camera {D:.3f} m above floor, tilt {np.degrees(np.arccos(n[2])):.2f} deg (tracker removes it)')
                lines.append(f'yaml: mount_x_m {mx:+.3f}  mount_y_m {my:+.3f}  mount_yaw_deg {np.degrees(yaw):+.2f}')
                if corners is not None:
                    for i in range(4):
                        cv2.line(vis, tuple(corners[i].astype(int)), tuple(corners[(i + 1) % 4].astype(int)), (0, 0, 255), 2)
                    cv2.line(vis, tuple(corners[0].astype(int)), tuple(corners[2].astype(int)), (0, 0, 255), 1)
                    cv2.line(vis, tuple(corners[1].astype(int)), tuple(corners[3].astype(int)), (0, 0, 255), 1)
                    dg = diag_centre(corners)
                    cv2.drawMarker(vis, tuple(dg.astype(int)), (0, 0, 255), cv2.MARKER_CROSS, 60, 3)
                    tc = to2(to3(*dg))
                    F = [to2(to3(*c)) for c in corners]                       # tl, tr, br, bl in the tracker frame
                    sides = [np.linalg.norm(F[i] - F[(i + 1) % 4]) for i in range(4)]
                    # tape rotation: mean direction of the 4 sides, each folded onto the +x axis
                    angs = [np.arctan2(*(F[1] - F[0])[::-1]), np.arctan2(*(F[2] - F[3])[::-1]),
                            np.arctan2(*(F[0] - F[3])[::-1]) - np.pi / 2, np.arctan2(*(F[1] - F[2])[::-1]) - np.pi / 2]
                    rot = float(np.arctan2(np.mean(np.sin(angs)), np.mean(np.cos(angs))))
                    samples.append((tc, rot, sides, np.array(corners)))
                    w_c = to_world(tc)
                    w_corn = [to_world(f) for f in F]
                    lines.append(f'{colour} tape: sides {", ".join(f"{s_:.3f}" for s_ in sides)} m, turned {np.degrees(rot):+.2f} deg')
                    lines.append(f'TAPE CENTRE in flight frame: x {w_c[0]*100:+5.1f} cm  y {w_c[1]*100:+5.1f} cm  (0 = aligned)')
                    lines.append('tape corners in flight frame: ' + '  '.join(f'({c[0]:+.2f},{c[1]:+.2f})' for c in w_corn))
                    lines.append(f'tape centre vs under-lens: x {tc[0]*100:+5.1f} cm  y {tc[1]*100:+5.1f} cm')
                    yaw_new = -rot + np.radians(float(cam.get('world_axis_turn_deg', 0.0)))   # tag axisturn
                    Rn = np.array([[np.cos(yaw_new), -np.sin(yaw_new)], [np.sin(yaw_new), np.cos(yaw_new)]])
                    off = -Rn @ tc
                    lines.append(f'  -> to align: mount_x_m {off[0]:+.3f}  mount_y_m {off[1]:+.3f}  mount_yaw_deg {np.degrees(yaw_new):+.2f}'
                                 '   (run with --write)')
                else:
                    lines.append('tape square not found (try --tape white / --tape black)')
            else:
                lines.append('waiting for the depth floor fit ...')
            legend = 'RED+ tape centre   GREEN x under lens   BLUE square image centre   MAGENTA o flight (0,0) + axes'
            for i, t in enumerate([legend] + lines):
                cv2.putText(vis, t, (12, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
                cv2.putText(vis, t, (12, 26 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            if args.write:
                if len(samples) >= 40:
                    tcs = np.array([q[0] for q in samples]); rots = np.array([q[1] for q in samples])
                    sd = tcs.std(0)
                    side = np.median([q[2] for q in samples], 0)
                    if sd.max() > 0.01 or np.degrees(rots.std()) > 0.5:
                        print(f'tape measurement unsteady (sd {(sd*100).round(2)} cm, {np.degrees(rots.std()):.2f} deg): '
                              'nothing written. Clear the tape edges and retry.')
                        raise SystemExit(3)
                    if np.ptp(side) > 0.10:
                        print(f'tape sides {side.round(3)} m differ by > 10 cm: wrong lines? nothing written.')
                        raise SystemExit(3)
                    corners_med = np.median(np.stack([q[3] for q in samples]), 0)
                    os.makedirs(args.record_dir, exist_ok=True)
                    shot = os.path.join(args.record_dir, time.strftime('tape_cal_%Y%m%d_%H%M%S.png'))
                    cv2.imwrite(shot, vis)
                    print(f'tape seen in {len(samples)} frames (centre sd {(sd*1000).round(1)} mm), picture: {shot}')
                    if args.measure_only:
                        json.dump({'t_unix': time.time(), 'corners_px': corners_med.tolist(), 'K': list(K),
                                   'colour': colour, 'own_floor': {'up': (-plane[0]).tolist(), 'height_m': plane[1]}},
                                  open(args.measure_only, 'w'), indent=1)
                        print('tape corners saved to', args.measure_only, '(the floor frame comes from the tracker next)')
                        return
                    update_mount(args, corners_med, K, -plane[0], plane[1], colour, 'own depth floor fit')
                    print('Done. (If the tracker is already running, restart it.)')
                    return
                if time.time() - t0 > 40:
                    print(f'only {len(samples)} good tape frames in 40 s (tape hidden / not in view?): nothing written.')
                    raise SystemExit(3)
                continue
            if args.once:
                if time.time() - t0 > 3 and plane is not None:
                    cv2.imwrite('show_centres.png', vis)
                    print('\n'.join(lines))
                    print('saved', os.path.abspath('show_centres.png'))
                    return
                continue
            if not paused:
                cv2.imshow('centres', vis)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord('q'), 27):
                break
            if k == ord('p'):
                paused = not paused
            if k == ord('s'):
                fn = time.strftime('centres_%H%M%S.png')
                cv2.imwrite(fn, vis)
                print('saved', os.path.abspath(fn))
    finally:
        pipe.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
