"""Mission Setup (Step 3): what a hardware run would use, read with the repo's own loaders. READ-ONLY: nothing here
writes a file, sets a parameter or starts a process.

Three kinds of drone identity are kept apart on purpose:
  physical  the drone's entry in hardware.yaml (D1..D4 there): its IP, marker and calibration profile travel with it
  marker    the ArUco id on top of the drone (hardware.yaml drones.<physical>.marker_id)
  run id    the id a hardware run uses on its ROS topics (/swarm/D1/...). hardware_mission.launch.py drones:=m3,m1
            renumbers the selected drones D1, D2 ... in that order (swarm_v4.hardware.config._select_drones), and
            the executive arms them in run-id order, run id k at (k-1) x takeoff.stagger_s.
"""
from __future__ import annotations

import os
import re
import shlex
import threading

from . import repo  # noqa: F401  (puts src/swarm_v4 on sys.path)
from swarm_v4.hardware import config as hwc
from swarm_v4 import params as P

LAUNCH_FILE = os.path.join(repo.PKG_SRC, 'launch', 'hardware_mission.launch.py')
CONFIG_DIR = os.path.join(repo.PKG_SRC, 'config')
# hardware_mission.launch.py DeclareLaunchArgument defaults (checked against the launch file by
# tests/dashboard/test_hw_setup.py, so a change there fails the test instead of showing stale values here)
LAUNCH_DEFAULTS = {'task': 'line', 'wave_seconds': '18.0', 'max_seconds': '120.0', 'vision': 'd455',
                   'd455_port': '0', 'dry_run': 'true', 'drones': '', 'estimator': 'auto', 'params_file': '',
                   'hardware_config': '', 'autostart': 'true', 'link_schedule': 'free', 'command_delay_s': '',
                   'max_link_round_trip_s': '', 'preflight_max_sigma_m': '', 'preflight_ground_tol_m': '',
                   'preflight_timeout_s': '', 'controller_max_sigma_m': '', 'rc_per_rad': '',
                   'rc_per_mps2_thrust': '', 'skip_calibration': 'false', 'log': 'true', 'log_dir': '', 'rviz': 'false'}
TASKS_ALLOWED = ('line', 'circle', 'hover', 'line,circle', 'circle,line')      # = hardware_mission.launch.py
PROFILE_KEYS = [k for k in hwc.DRONE_DEFAULTS if k not in ('ip', 'port', 'marker_id')]
_env_lock = threading.Lock()


class SetupError(ValueError):
    pass


def parse_launch_args(text: str) -> tuple[dict, list]:
    """'task:=circle drones:=m3,m1' -> ({'task': 'circle', 'drones': 'm3,m1'}, warnings)."""
    out, warnings = {}, []
    for tok in shlex.split(text or ''):
        m = re.fullmatch(r'([A-Za-z_][A-Za-z0-9_]*):=(.*)', tok)
        if not m:
            warnings.append(f'ignored {tok!r}: launch arguments are written name:=value')
            continue
        k, v = m.group(1), m.group(2)
        if k not in LAUNCH_DEFAULTS:
            warnings.append(f'{k}:= is not an argument of hardware_mission.launch.py (ignored)')
            continue
        out[k] = v
    return out, warnings


def _load_hw(path: str, selection: str, require_complete: bool):
    """load_hardware_config with SWARM_HARDWARE_DRONES = selection for this call only (the loader reads the env)."""
    with _env_lock:
        old = os.environ.get(hwc.DRONES_ENV)
        os.environ[hwc.DRONES_ENV] = selection
        try:
            return hwc.load_hardware_config(path, require_complete=require_complete)
        finally:
            if old is None:
                os.environ.pop(hwc.DRONES_ENV, None)
            else:
                os.environ[hwc.DRONES_ENV] = old


def _f(v, nd=3):
    try:
        return None if v is None else round(float(v), nd)
    except (TypeError, ValueError):
        return None


def camera_mode(vision: str, d455_port: str) -> dict:
    v = (vision or 'd455').strip().lower()
    if v == 'browser':
        return {'mode': 'webcam', 'label': 'RGB webcam (browser capture page, port 8080)', 'tracksOn': 'hw_vision_node'}
    try:
        port = int(d455_port or 0)
    except ValueError:
        port = 0
    if port > 0:
        return {'mode': 'd455_tcp', 'label': f'Native D455F RGB-D, tracker on another host (TCP :{port})',
                'tracksOn': f'd455_bridge_node <- TCP :{port}', 'tcpPort': port}
    return {'mode': 'd455_local', 'label': 'Native D455F RGB-D, tracker on this machine (ROS topics)',
            'tracksOn': 'd455_bridge_node <- /drone_<marker>/pose'}


def mission_setup(launch_args_text: str = '') -> dict:
    """Everything the Mission Setup tab shows. Raises SetupError only for an unreadable config."""
    overrides, warnings = parse_launch_args(launch_args_text)
    eff = {**LAUNCH_DEFAULTS, **overrides}
    task = ','.join(t.strip() for t in eff['task'].lower().split(',') if t.strip())
    if task not in TASKS_ALLOWED:
        warnings.append(f'task {task!r} would be refused by the launch (allowed: {", ".join(TASKS_ALLOWED)})')
    try:
        params = P.load_params(eff['params_file'].strip() or os.path.join(CONFIG_DIR, 'mission.yaml'))
    except Exception as exc:  # noqa: BLE001
        raise SetupError(f'mission.yaml could not be read: {exc}') from exc
    hw_path = eff['hardware_config'].strip()
    try:
        cfg_all = _load_hw(hw_path, '', False)
    except Exception as exc:  # noqa: BLE001
        raise SetupError(f'hardware.yaml could not be read: {exc}') from exc
    complete_problems = []
    try:
        _load_hw(hw_path, '', True)
    except Exception as exc:  # noqa: BLE001
        complete_problems = [ln.strip(' -') for ln in str(exc).splitlines()[1:]] or [str(exc)]

    # physical drones, in file order
    physical = []
    for name, e in cfg_all['drones'].items():
        prof = {k: e.get(k) for k in PROFILE_KEYS}
        changed = [k for k in PROFILE_KEYS if e.get(k) != hwc.DRONE_DEFAULTS[k]]
        physical.append({'physical': name, 'markerId': int(e['marker_id']), 'ip': e.get('ip'), 'port': e.get('port'),
                         'profile': prof, 'profileSet': changed})
    by_marker = {p['markerId']: p['physical'] for p in physical}

    # the selection the launch would apply (drones:=...), as run id -> physical drone
    selection, session, sel_error = eff['drones'].strip(), [], None
    try:
        cfg_sel = _load_hw(hw_path, selection, False)
        for run_id, e in cfg_sel['drones'].items():
            session.append({'runId': run_id, 'markerId': int(e['marker_id']),
                            'physical': by_marker.get(int(e['marker_id']))})
    except Exception as exc:  # noqa: BLE001
        sel_error = str(exc)

    _, _, stagger = P.takeoff(params)
    fl, wave, ar = params.get('flight') or {}, params.get('wave') or {}, params.get('arena') or {}
    rot = params.get('rotation') or {}
    box = P.flight_box(params)
    try:
        start = [_f(v) for v in P.start_area(params)]      # imports the planner (scipy)
    except Exception as exc:  # noqa: BLE001
        start = None
        warnings.append(f'start area not computed here ({type(exc).__name__}: {exc})')
    pf = P.preflight_values(params)
    hw_ar = cfg_all.get('arena') or {}
    if ar and any(abs(float(hw_ar[k]) - float(ar[k])) > 0.01 for k in ('size_x_m', 'size_y_m')):
        warnings.append(f'arena mismatch: hardware.yaml {hw_ar["size_x_m"]} x {hw_ar["size_y_m"]} m vs mission '
                        f'{ar["size_x_m"]} x {ar["size_y_m"]} m (the launch refuses this)')
    try:
        wave_s = float(eff['wave_seconds'])
    except ValueError:
        wave_s = None
        warnings.append(f'wave_seconds {eff["wave_seconds"]!r} is not a number')
    cam = cfg_all['camera']
    return {
        'files': {'mission': os.path.relpath(params.get('_path', ''), repo.REPO_ROOT).replace(os.sep, '/'),
                  'hardware': os.path.relpath(cfg_all['_path'], repo.REPO_ROOT).replace(os.sep, '/'),
                  'launch': os.path.relpath(LAUNCH_FILE, repo.REPO_ROOT).replace(os.sep, '/')},
        'launchArgs': {'given': overrides, 'source': launch_args_text.strip() or None,
                       'defaults': {k: LAUNCH_DEFAULTS[k] for k in ('task', 'wave_seconds', 'vision', 'd455_port',
                                                                   'dry_run', 'drones', 'max_seconds')}},
        'effective': {
            'task': task, 'waveSeconds': wave_s, 'maxSeconds': _f(eff['max_seconds']),
            'wavePeriodS': _f(wave.get('period_s')), 'waveAmplitudeM': _f(wave.get('amplitude_m')),
            'rotationPeriodS': _f(rot.get('period_s')),
            'hoverHeightM': _f(fl.get('hover_height_m')), 'maxSpeedMps': _f(fl.get('max_speed_mps')),
            'staggerS': _f(stagger), 'dryRun': str(eff['dry_run']).strip().lower() in ('1', 'true', 'yes', 'on'),
            'camera': camera_mode(eff['vision'], eff['d455_port']),
            'arena': {'sizeX': _f(ar.get('size_x_m')), 'sizeY': _f(ar.get('size_y_m')),
                      'maxHeight': _f(ar.get('max_height_m')),
                      'geofence': None if not box else {'halfX': _f(box[0]), 'halfY': _f(box[1])},
                      'startArea': start,
                      'hardware': {'sizeX': _f(hw_ar.get('size_x_m')), 'sizeY': _f(hw_ar.get('size_y_m'))}},
            'preflight': {k: _f(v) for k, v in pf.items()},
            'cameraMount': {'heightM': _f(cam.get('mount_height_m')), 'yawDeg': _f(cam.get('mount_yaw_deg')),
                            'calibrationFile': os.path.basename(cam.get('calibration_file') or '') or None},
            'webcamPort': int(cam.get('http_port') or 8080),
        },
        'drones': physical,
        'selection': {'value': selection, 'session': session, 'error': sel_error},
        'warnings': warnings,
        'incomplete': complete_problems,
    }
