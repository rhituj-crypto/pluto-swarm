"""v4 mission on REAL Pluto drones seen by an overhead camera.

With no arguments (except dry_run) it flies the usual setup: D455 tracker on this machine, task line, 18 s of wave,
config/mission.yaml and config/hardware.yaml. Camera inputs (all supported):
  vision:=d455 d455_port:=0     Intel RealSense D455 tracker on this machine (default; ./run_d455_tracker.sh)
  vision:=d455 d455_port:=8091  D455 tracker running on another host (e.g. Windows) streaming over TCP
  vision:=browser               any webcam through the browser capture page on port 8080 (RGB estimator by default)

  camera ──detections──> estimator ──estimated_state──┐
  Pluto drones <──MSP/TCP──> pluto_bridge_node ──baro / imu_heading / telemetry──────────────┘         v
        ^ rc_candidates (controller + supervisor)                                  v4_executive_node (mission)
  controller_node <──desired_trajectory / formation_status── v4_supervisor_node <──mission_trajectory──┘

The estimator, executive, supervisor and controller are the SAME nodes the simulation uses; only the two ends
(plant -> pluto_bridge_node, camera + perception -> hw_vision_node) are replaced. Every node runs on the system
clock (use_sim_time false).

Everything site specific comes from ONE file: hardware_config:=/path/hardware.yaml (drone IPs, camera calibration,
arena, RC maps). The launch refuses to start while that file is incomplete and lists every missing value.

  dry_run:=true (DEFAULT)   the drones are never armed and no stick commands are sent; the rest runs for real
  dry_run:=false            arm commands and RC are sent to the drones
  skip_calibration:=true    run without a camera calibration file (nominal lens; TEST USE, positions biased)
  drones:=m2,m3             fly the drones with marker 2 and marker 3 (renumbered D1, D2 for this run)
  drones:=2 / drones:=D1,D2 fly the first two drones of the config; empty = all listed.
                            Preflight requires EVERY flown drone, so one drone on the floor needs e.g. drones:=m3.
"""
import json
import math
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from swarm_v4.run_options import parse_bool
from swarm_v4.swarm_size import check_drone_count


# 2026-12-04 (tag mvyaml): the heading age limit (was HEADING_MAX_AGE_S = 0.30 here) is hardware.yaml link.heading_max_age_s;
# camera ages, the supervisor fallback offset and rc.per_rad / rc.per_mps2_thrust are in hardware.yaml too; preflight
# limits and controller input ages are in mission.yaml (preflight, controller_timing).

HARDWARE_MAX_DRONES = 4
# launch arguments copied into the per-run manifest (tag dashboard3_111346)
MANIFEST_LAUNCH_ARGS = ('task', 'wave_seconds', 'max_seconds', 'vision', 'd455_port', 'dry_run', 'drones', 'estimator',
                        'params_file', 'hardware_config', 'link_schedule', 'skip_calibration', 'autostart')
TASKS_ALLOWED = ('line', 'circle', 'hover', 'line,circle', 'circle,line')
ARENA_MATCH_TOL_M = 0.01


def check_hardware_drone_count(n: int):
    """Real flights: 1-4 drones (the simulator handles 5-10)."""
    if n > HARDWARE_MAX_DRONES:
        raise ValueError(f'hardware supports 1-{HARDWARE_MAX_DRONES} drones (got {n}); '
                         'use ./run_v4_mission.sh -n N for 5-10 in simulation')


def parse_task(task: str) -> list:
    """'line' / 'circle' / 'hover' / 'line,circle' / 'circle,line' -> list of tasks; anything else is refused."""
    t = ','.join(x.strip() for x in str(task).strip().lower().split(',') if x.strip())
    if t not in TASKS_ALLOWED:
        raise ValueError(f'task {task!r} is not allowed; use one of: {", ".join(TASKS_ALLOWED)}')
    return t.split(',')


def floor_assist_json(cfg: dict) -> str:
    """2026-12-05 (tag d3assist): per-drone floor assist from hardware.yaml (ids after drones:= renumbering) as JSON."""
    out = {}
    for d, e in cfg['drones'].items():
        v = {k: float(e[f]) for k, f in (('rc', 'floor_assist_rc'), ('until_m', 'floor_assist_until_m'))
             if e.get(f) is not None}
        if v:
            out[d] = v
    return json.dumps(out) if out else ''


def check_arena_match(cfg: dict, params: dict):
    """The arena perception uses (hardware config) must be the arena the mission plans in (params file), +-1 cm."""
    a_hw, a_p = cfg.get('arena') or {}, params.get('arena') or {}
    hw = (float(a_hw['size_x_m']), float(a_hw['size_y_m']))
    if not a_p:
        raise ValueError(f'params file {params.get("_path")} has no arena section; hardware config arena is '
                         f'{hw[0]:.3f} x {hw[1]:.3f} m')
    pm = (float(a_p['size_x_m']), float(a_p['size_y_m']))
    if any(abs(a - b) > ARENA_MATCH_TOL_M for a, b in zip(hw, pm)):
        raise ValueError(f'arena mismatch: hardware config {cfg.get("_path")} {hw[0]:.3f} x {hw[1]:.3f} m vs params '
                         f'{params.get("_path")} {pm[0]:.3f} x {pm[1]:.3f} m (must agree within 1 cm)')


def _yaml_or_arg(arg: str, yaml_value) -> float:
    """A launch argument left empty ('') means: use the YAML value."""
    return float(arg) if str(arg).strip() else float(yaml_value)


def hardware_timing_line(cfg: dict) -> str:
    """The hardware.yaml values the launch hands to the nodes (start-up log)."""
    return (f"hardware: link.heading_max_age_s={cfg['link']['heading_max_age_s']:g} "
            f"link.command_delay_s={cfg['link']['command_delay_s']:g} link.max_round_trip_s={cfg['link']['max_round_trip_s']:g} "
            f"camera.max_age_s_d455={cfg['camera']['max_age_s_d455']:g} "
            f"camera.max_age_s_browser={cfg['camera']['max_age_s_browser']:g} "
            f"camera.ready_max_age_s={cfg['camera']['ready_max_age_s']:g} rc.per_rad={cfg['rc']['per_rad']:g} "
            f"rc.per_mps2_thrust={cfg['rc']['per_mps2_thrust']:g} "
            f"rc.throttle.fallback_below_hover_counts={cfg['rc']['throttle']['fallback_below_hover_counts']:g}")


def startup_summary(cfg: dict, params: dict, tasks: list, wave_s: float, camera: str, estimator: str,
                    dry_run: bool) -> str:
    """One block for the operator: what will fly, where, with which camera."""
    from swarm_v4.params import flight_box, start_area
    fl, fo, ar = (params.get(k) or {} for k in ('flight', 'formation', 'arena'))
    circle = fo.get('circle') or {}
    radius = circle.get('radius_m', fo.get('circle_radius_m'))
    box = flight_box(params)
    x0, x1, y0, y1 = start_area(params)
    fmt = lambda v, f='{:.2f}': '-' if v is None else f.format(float(v))
    lines = [
        f"mission : {os.path.basename(params.get('_path', '?'))}  task {','.join(tasks)}  wave {wave_s:g} s  "
        f"hover {fmt(fl.get('hover_height_m'))} m  spacing {fmt(fo.get('spacing_m'))} m  circle r {fmt(radius)} m",
        f"arena   : {fmt(ar.get('size_x_m'), '{:.1f}')} x {fmt(ar.get('size_y_m'), '{:.1f}')} m   "
        + (f'geofence x +-{box[0]:.2f} y +-{box[1]:.2f}' if box else 'geofence -')
        + f'   start area x {x0:+.2f}..{x1:+.2f} y {y0:+.2f}..{y1:+.2f}',
        'drones  : ' + '  '.join(f'{d}=marker {e["marker_id"]} ({e["ip"] or "no ip"})' for d, e in cfg['drones'].items()),
        f'camera  : {camera}   estimator {estimator}   dry_run {str(dry_run).lower()}',
    ]
    return '\n'.join(lines)


def _hardware_params_file():
    """config/mission.yaml next to the hardware config: source tree first, then the install."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.path.normpath(os.path.join(here, '..', 'config', 'mission.yaml'))]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory('swarm_v4'), 'config', 'mission.yaml'))
    except Exception:
        pass
    for c in candidates:
        if os.path.isfile(c):
            return c
    raise FileNotFoundError('mission.yaml not found; pass params_file:=/path')


def _start(context):
    from swarm_v4.hardware import camera_model as CM
    from swarm_v4.hardware.config import drone_summary, load_hardware_config
    from swarm_v4.params import load_params

    from swarm_v4.hardware.config import DRONES_ENV, SKIP_CALIBRATION_ENV, selected_drones

    L = lambda k: LaunchConfiguration(k).perform(context)
    dry_run = parse_bool(L('dry_run'))
    skip_cal = parse_bool(L('skip_calibration'))
    vision = L('vision').strip().lower()
    if vision not in ('browser', 'd455'):
        raise ValueError(f"vision must be 'browser' or 'd455' (got {vision!r})")
    use_d455 = vision == 'd455'
    if use_d455:
        skip_cal = True        # the D455f tracker uses the camera's factory intrinsics; no webcam calibration file
    sel = selected_drones(L('drones'))
    check_hardware_drone_count(len(sel))
    tasks = parse_task(L('task'))
    selection = ','.join(sel)
    # same pattern as skip_calibration: this process and every node load the config with the same selection
    os.environ[DRONES_ENV] = selection
    pre = [SetEnvironmentVariable(DRONES_ENV, selection)]
    if skip_cal:
        # this process loads the config below; the nodes load it again, so they get the switch through their env
        os.environ[SKIP_CALIBRATION_ENV] = '1'
        pre.append(SetEnvironmentVariable(SKIP_CALIBRATION_ENV, '1'))
    cfg = load_hardware_config(L('hardware_config').strip(), require_complete=True)     # raises with every problem
    if use_d455:
        port = int(L('d455_port'))
        pre.append(LogInfo(msg='VISION: D455 ArUco tracker -> ' + (
            f'TCP :{port} (tracker on another host; on Windows: powershell -File '
            r'<repo>\tools\run_d455_windows.ps1)' if port > 0 else
            'ROS topics (run ./run_d455_tracker.sh in another terminal)') +
            '; drone barometer IGNORED by estimator and supervisor'))
    elif cfg.get('_calibration_bypassed'):
        pre.append(LogInfo(msg='*** CAMERA CALIBRATION BYPASSED (skip_calibration): nominal '
                               f'{cfg["camera"]["nominal_hfov_deg"]} deg lens, no distortion; depth = marker-size '
                               'range + barometer. Positions are biased, worst near the image edges. TEST USE ONLY ***'))
    config_path = cfg['_path']
    ids = list(cfg['drones'])
    check_drone_count(len(ids), 'hardware config drones')
    check_hardware_drone_count(len(ids))
    lead = _yaml_or_arg(L('command_delay_s'), cfg['link']['command_delay_s'])
    max_rtt = _yaml_or_arg(L('max_link_round_trip_s'), cfg['link']['max_round_trip_s'])
    estimator_choice = L('estimator').strip().lower()
    if estimator_choice not in ('auto', 'rgb', 'legacy'):
        raise ValueError(f"estimator must be 'auto', 'rgb' or 'legacy' (got {estimator_choice!r})")
    if use_d455:
        # the D455 tracker sends 3-D camera points: only the legacy estimator takes them
        pre.append(LogInfo(msg='ESTIMATOR: legacy (required by vision:=d455'
                               + ('; estimator:=rgb ignored)' if estimator_choice == 'rgb' else ')')))
        use_rgb_estimator = False
    else:
        use_rgb_estimator = estimator_choice in ('auto', 'rgb')       # browser path: rgb unless legacy is asked for
    params = load_params(L('params_file').strip() or _hardware_params_file())
    params_file = params.get('_path', '')
    from swarm_v4.params import controller_timing, preflight_values, timing_summary
    pf, ct = preflight_values(params), controller_timing(params)
    # launch arguments left '' use the YAML (mission.yaml preflight / hardware.yaml rc); a value given overrides it
    pf_max_sigma = _yaml_or_arg(L('preflight_max_sigma_m'), pf['max_sigma_m'])
    pf_ground_tol = _yaml_or_arg(L('preflight_ground_tol_m'), pf['ground_tol_m'])
    pf_timeout = _yaml_or_arg(L('preflight_timeout_s'), pf['timeout_s'])
    ctl_max_sigma = _yaml_or_arg(L('controller_max_sigma_m'), pf['controller_max_sigma_m'])
    rc_per_rad = _yaml_or_arg(L('rc_per_rad'), cfg['rc']['per_rad'])
    rc_per_mps2 = _yaml_or_arg(L('rc_per_mps2_thrust'), cfg['rc']['per_mps2_thrust'])
    heading_age = float(cfg['link']['heading_max_age_s'])
    ready_age = float(cfg['camera']['ready_max_age_s'])
    check_arena_match(cfg, params)
    port = int(L('d455_port'))
    camera = ((f'd455 (tcp :{port})' if port > 0 else 'd455 (local)') if use_d455
              else 'browser (http://localhost:8080)')
    summary = startup_summary(cfg, params, tasks, float(L('wave_seconds')), camera,
                              'rgb' if use_rgb_estimator else 'legacy', dry_run)
    run_dir = L('log_dir') or os.path.expanduser('~/swarm_hw_logs/' + ('dry_' if dry_run else 'live_')
                                                + time.strftime('%Y%m%d_%H%M%S'))

    # what the planner needs to know about the camera: height, field of view, image shape, marker size
    cam = cfg['camera']
    width, height = int(cam['request_width']), int(cam['request_height'])
    if cam['calibration_file']:
        intr = CM.scale_intrinsics(CM.load_intrinsics(cam['calibration_file']), width, height)
    else:
        intr = CM.nominal_intrinsics(width, height, float(cam['nominal_hfov_deg']))
    hfov = CM.hfov_deg(intr)
    yaw = abs(float(cam['mount_yaw_deg'])) % 180.0
    if 45.0 < yaw < 135.0:                       # camera turned a quarter: the long image side lies along world y
        hfov = math.degrees(2 * math.atan(height / (2 * intr.fx)))
        width, height = height, width

    common = {'drone_ids': ids, 'use_sim_time': False}
    hw = {'hardware_config': config_path, 'require_complete': True}
    nodes = [
        *pre,
        LogInfo(msg=f'HARDWARE mission: {len(ids)} drones {ids}, config {config_path}, params {params_file}, '
                    f'logs {run_dir}' + (f' (selected with drones:={selection})' if selection else '')),
        LogInfo(msg=drone_summary(cfg)),
        LogInfo(msg='START-UP SUMMARY\n' + summary),
        LogInfo(msg='EFFECTIVE VALUES\n' + '\n'.join(timing_summary(params)) + '\n' + hardware_timing_line(cfg)
                    + f'\nlaunch overrides used: preflight max_sigma {pf_max_sigma:g} ground_tol {pf_ground_tol:g} '
                      f'timeout {pf_timeout:g}, controller_max_sigma {ctl_max_sigma:g}, rc_per_rad {rc_per_rad:g}, '
                      f'rc_per_mps2_thrust {rc_per_mps2:g}'),
        LogInfo(msg='DRY RUN: drones will NOT be armed (dry_run:=false to fly)' if dry_run else
                    '*** LIVE: drones WILL be armed and flown ***'),
        Node(package='swarm_v4', executable='pluto_bridge_node', name='swarm_pluto_bridge', output='screen',
             parameters=[{**common, **hw, 'dry_run': dry_run,
                          **({'link_schedule': L('link_schedule').strip()} if L('link_schedule').strip() else {})}]),
        (Node(package='swarm_v4', executable='d455_bridge_node', name='swarm_d455_bridge', output='screen',
              parameters=[{**common, **hw, 'tcp_port': int(L('d455_port'))}]) if use_d455 else
         Node(package='swarm_v4', executable='hw_vision_node', name='swarm_hw_vision', output='screen',
              parameters=[{**common, **hw, 'rgb_rays': use_rgb_estimator}])),
        # the "clock sync" exchange measures the radio link here: the bridge answers a probe only after a real
        # MSP round trip with that drone (drones have no clock of their own on this link, offset = 0)
        Node(package='swarm_v4', executable='clock_sync_node', name='swarm_clock_sync', output='screen',
             parameters=[{**common, 'clock_resolution_s': 0.0, 'max_round_trip_s': max_rtt,
                          'max_uncertainty_s': max_rtt / 2.0}]),
        # estimator:=rgb (default) = ray + marker-size range + barometer estimator built for a monocular webcam
        # (docs/RGB_ESTIMATOR.md); estimator:=legacy = the original estimator fed with a back-projected 3-D point.
        *([Node(package='swarm_v4', executable='rgb_estimator_node', name='swarm_gcs_rgb', output='screen',
                parameters=[{**common, 'command_delay_s': lead, 'ready_max_xy_age_s': ready_age,
                             'ready_max_z_age_s': ready_age,
                             'marker_lift_m': float(cfg['marker']['height_above_com_m'])}])]
          if use_rgb_estimator else
          [Node(package='swarm_v4', executable='estimator_node', name='swarm_gcs_v4', output='screen',
                parameters=[{**common, 'command_delay_s': lead, 'v4_mode': True,
                             'ready_max_xy_age_s': ready_age, 'ready_max_z_age_s': ready_age,
                             # same bound the controller enforces (default 0.026 is the simulator's RGB-D value)
                             'flight_ready_sigma_m': ctl_max_sigma,
                             'heading_relay_max_age_s': heading_age,
                             # depth camera: height from the camera only (the Pluto baro drifts metres, see
                             # estimator_node use_baro)
                             'use_baro': not use_d455,
                             # the Windows -> WSL hop can add 120-190 ms (live_20261119_235650: all frames 'old')
                             'camera_max_age_s': float(cfg['camera']['max_age_s_d455'] if use_d455
                                                       else cfg['camera']['max_age_s_browser'])}])]),
        Node(package='swarm_v4', executable='v4_executive_node', name='swarm_v4_executive', output='screen',
             parameters=[{**common, 'tasks': tasks, 'wave_seconds': float(L('wave_seconds')),
                          'max_seconds': float(L('max_seconds')), 'command_delay_s': lead,
                          'camera_height_m': float(cam['mount_height_m']), 'hfov_deg': float(hfov),
                          'image_width': width, 'image_height': height,
                          'marker_side_m': float(cfg['marker']['size_m']),
                          'min_start_sep_m': float(cfg['mission']['min_start_sep_m']),
                          'preflight_max_sigma_m': pf_max_sigma,
                          'preflight_ground_tol_m': pf_ground_tol,
                          'preflight_timeout_s': pf_timeout,
                          'autostart': parse_bool(L('autostart')), 'report_dir': run_dir,
                          'params_file': params_file}]),
        Node(package='swarm_v4', executable='v4_supervisor_node', name='swarm_v4_supervisor', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'params_file': params_file,
                          # direct throttle mode: the supervisor's own RC (fallback hold / descent, often blind on
                          # height) is centred 60 counts BELOW the configured hover. Hover moves ~+-60 counts with the
                          # battery; centred on it, the blind "landing" throttle CLIMBED a fresh drone to 1.9 m
                          # (live_20261119_235650). Below hover it can only sink.
                          'hover_rc': float(cfg['rc']['throttle']['center_in'])
                          - (float(cfg['rc']['throttle']['fallback_below_hover_counts'])
                             if cfg['rc']['throttle']['mode'] == 'direct' else 0.0),
                          'rc_per_rad': rc_per_rad, 'rc_per_mps2': rc_per_mps2,
                          'use_baro': not use_d455}]),
        Node(package='swarm_v4', executable='controller_node', name='swarm_cascaded_controller', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'enable_preview': True, 'require_flight_ready': False,
                          'require_source_ages': ct['require_source_ages'],
                          'max_xy_observation_age_s': ct['max_xy_observation_age_s'],
                          'max_z_observation_age_s': ct['max_z_observation_age_s'],
                          'max_estimator_age_s': ct['max_estimator_age_s'],
                          'max_reference_age_s': ct['max_reference_age_s'],
                          'max_heading_age_s': heading_age, 'max_sigma_m': ctl_max_sigma,
                          'hover_rc_preflight_placeholder': float(cfg['rc']['throttle']['center_in']),
                          'rc_per_rad': rc_per_rad, 'rc_per_mps2_thrust': rc_per_mps2,
                          'fallback_hover_on_block': True, 'params_file': params_file,
                          'tick_on_estimate': True, 'compute_deadline_s': ct['compute_deadline_s'],
                          'floor_assist_per_drone_json': floor_assist_json(cfg)}]),
    ]
    if parse_bool(L('log')):
        # 2026-12-05 (tag dashboard3_111346): per-run manifest (code revision, effective settings, camera mode, drone
        # mapping) from the values loaded above; the recorder writes it as <run_dir>/manifest.json. Never stops a launch.
        try:
            from swarm_v4.params import takeoff as params_takeoff
            from swarm_v4.run_manifest import build as build_manifest
            manifest = build_manifest(
                cfg, params, tasks=tasks, wave_s=float(L('wave_seconds')), max_s=float(L('max_seconds')),
                camera={'mode': ('d455_tcp' if port > 0 else 'd455_local') if use_d455 else 'webcam', 'label': camera},
                estimator='rgb' if use_rgb_estimator else 'legacy', dry_run=dry_run, selection=selection,
                stagger_s=params_takeoff(params)[2],
                overrides={'command_delay_s': lead, 'max_link_round_trip_s': max_rtt, 'preflight_max_sigma_m': pf_max_sigma,
                           'preflight_ground_tol_m': pf_ground_tol, 'preflight_timeout_s': pf_timeout,
                           'controller_max_sigma_m': ctl_max_sigma, 'rc_per_rad': rc_per_rad,
                           'rc_per_mps2_thrust': rc_per_mps2},
                launch_args={k: L(k) for k in MANIFEST_LAUNCH_ARGS},
                repo_dirs=[os.path.dirname(config_path), os.getcwd(), os.path.dirname(os.path.realpath(__file__))])
        except Exception as exc:  # noqa: BLE001
            manifest = {'schema': 'pluto-run-manifest/1', 'error': f'manifest not built: {exc}'}
        nodes.append(Node(package='swarm_v4', executable='hw_recorder_node', name='swarm_hw_recorder',
                          output='screen', parameters=[{**common, 'run_dir': run_dir, 'config_json': json.dumps(
                              {'dry_run': dry_run, 'tasks': tasks, 'hardware_config': config_path,
                               'params_file': params_file, 'command_delay_s': lead, 'manifest': manifest},
                              default=str)}]))
    if parse_bool(L('rviz')):
        from ament_index_python.packages import get_package_share_directory
        rv = os.path.join(get_package_share_directory('swarm_v4'), 'rviz', 'v4_mission.rviz')
        nodes.append(Node(package='swarm_v4', executable='v4_path_viz_node', name='swarm_v4_path_viz', output='screen',
                          parameters=[{**common, 'trail_len': 300}]))
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rv], output='log'))
    return nodes


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        A('hardware_config', default_value='',
          description='hardware.yaml (drone IPs, camera, arena, RC maps). Empty = env SWARM_HARDWARE_CONFIG, then '
                      'the packaged config/hardware.yaml'),
        A('link_schedule', default_value='free', choices=['', 'free', 'williams'],
          description='RC send schedule for the drone links: free (default) = each link on its own timer; '
                      'williams = experimental balanced Latin square send slots (swarm_v4/hardware/link_schedule.py); '
                      'empty = link.schedule from the hardware config'),
        A('estimator', default_value='auto', choices=['auto', 'rgb', 'legacy'],
          description='auto (default) = legacy with vision:=d455, rgb with vision:=browser; rgb = RGB-only estimator '
                      '(pixel ray + marker-size range + barometer, browser only); legacy = original estimator'),
        A('vision', default_value='d455', choices=['browser', 'd455'],
          description='d455 + d455_port:=0 = Intel RealSense D455 tracker on this machine (default); '
                      'd455 + d455_port:=8091 = D455 tracker running on another host (e.g. Windows) streaming over TCP; '
                      'browser = any webcam through the browser capture page on port 8080 (RGB)'),
        A('d455_port', default_value='0',
          description='vision:=d455 input: 0 (default) = ROS topics from ./run_d455_tracker.sh on this machine; '
                      '> 0 = TCP port of a tracker on another host (tools/d455_windows_sender.py, e.g. 8091)'),
        A('dry_run', default_value='true',
          description='true = never arm, never send stick commands (everything else runs). false = FLY'),
        A('skip_calibration', default_value=EnvironmentVariable('SWARM_SKIP_CAMERA_CALIBRATION', default_value='false'),
          description='true = run without camera.calibration_file: nominal lens model, depth from marker size + '
                      'barometer (positions biased; TEST USE). A calibration file that is set is still used. '
                      'Default: env SWARM_SKIP_CAMERA_CALIBRATION, else false'),
        A('drones', default_value=EnvironmentVariable('SWARM_HARDWARE_DRONES', default_value=''),
          description='which drones of the hardware config fly: a count (3 = the first three), ids (D1,D2) or '
                      'markers (m2,m3 = the drones with these marker ids, renumbered D1, D2 in this order). Empty = every listed drone. Default: env SWARM_HARDWARE_DRONES'),
        A('task', default_value='line', description='line (default) | circle | hover (vertical take-off, hold the '
          'start point for wave_seconds, land) | line,circle | circle,line'),
        A('wave_seconds', default_value='18.0', description='travelling-wave duration per formation (18 s = 3 cycles)'),
        A('max_seconds', default_value='120.0', description='mission time limit after MISSION_START (then land)'),
        A('params_file', default_value='',
          description='drone / mission parameter YAML. Empty = config/mission.yaml (line and circle, 3 x 3 m floor, 1.0 m hover)'),
        A('autostart', default_value='true', description='start the mission as soon as every component is ready'),
        A('command_delay_s', default_value='',
          description="override; '' = hardware.yaml link.command_delay_s (0.06): controller -> actuator delay predicted ahead"),
        A('max_link_round_trip_s', default_value='',
          description="override; '' = hardware.yaml link.max_round_trip_s (0.15): slower MSP round trips = not synchronised"),
        A('preflight_max_sigma_m', default_value='',
          description="override; '' = mission.yaml preflight.max_sigma_m (0.06)"),
        A('preflight_ground_tol_m', default_value='',
          description="override; '' = mission.yaml preflight.ground_tol_m (0.15)"),
        A('preflight_timeout_s', default_value='', description="override; '' = mission.yaml preflight.timeout_s (8)"),
        A('controller_max_sigma_m', default_value='',
          description="override; '' = mission.yaml preflight.controller_max_sigma_m (0.13)"),
        A('rc_per_rad', default_value='', description="override; '' = hardware.yaml rc.per_rad (1000)"),
        A('rc_per_mps2_thrust', default_value='',
          description="override; '' = hardware.yaml rc.per_mps2_thrust (75, uncalibrated)"),
        A('log', default_value='true', description='record the run to <log_dir>/record.jsonl'),
        A('log_dir', default_value='', description='run folder (default ~/swarm_hw_logs/<dry|live>_<time>)'),
        A('rviz', default_value='false', description='true = also start RViz with the path view'),
        OpaqueFunction(function=_start)])
