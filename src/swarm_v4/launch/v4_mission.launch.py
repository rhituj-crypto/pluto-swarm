"""v4 full mission in ROS 2: ground start -> RGB-D perception -> GCS fusion -> executive -> supervisor -> PID -> 6-DoF plant.

  v4_plant_node ──ground_truth──> v4_rgbd_camera_node ──images──> v4_perception_node ──detections──> estimator_node(v4)
        ^  baro / imu_heading / telemetry ─────────────────────────────────────────────────────────────┘      │
        │                                                                                           estimated_state
  rc_candidates                                                                                              v
  controller_node <──desired_trajectory/formation_status── v4_supervisor_node <──mission_trajectory── v4_executive_node
        └─ control_status (tier / emergency) ─────────────────────────┘   └─ arm_cmd (disarm) ─> plant <─ arm_cmd (arm)

SIMULATION ONLY. No hardware bridge is started.
"""
import json
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from swarm_v4.run_options import parse_speed, parse_bool
from swarm_v4.swarm_size import check_drone_count, MIN_DRONES, MAX_DRONES

EXIT_DELAY_S = 3.0        # exit_on_end: seconds between MISSION_END (report written) and the shutdown (tag autoexit)

# config/fastdds_sim_shm.xml next to this launch file's real (source) location
_SHM_PROFILE = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config', 'fastdds_sim_shm.xml')
_SHM_PROFILE = _SHM_PROFILE if os.path.exists(_SHM_PROFILE) else ''


def _b(s):
    return str(s).strip().lower() in ('1', 'true', 'yes', 'on')


def _start(context):
    L = lambda k: LaunchConfiguration(k).perform(context)
    n = check_drone_count(int(L('drones')), 'drones')
    # simulation speed: `speed:=2x` (or 1x, 0.5x, 1.5 ...) wins; otherwise the legacy real_time_factor value
    speed_txt = L('speed').strip()
    rtf = parse_speed(speed_txt) if speed_txt else parse_speed(L('real_time_factor'))
    show_paths = parse_bool(L('show_paths'))
    trail_len = int(L('trail_len'))
    if trail_len < 2:
        raise ValueError('trail_len must be >= 2 points')
    marker_txt = L('path_markers').strip()
    path_markers = parse_bool(marker_txt) if marker_txt else _b(L('rviz'))   # default: with RViz
    task = L('task').strip().lower()
    tasks = ['circle', 'line'] if task == 'both' else [t.strip() for t in task.split(',') if t.strip()]
    if tasks != ['hover'] and (not tasks or any(t not in ('circle', 'line') for t in tasks)):
        raise ValueError('task must be hover, circle, line, both, or a comma list such as line,circle')
    ids = [f'D{i+1}' for i in range(n)]
    seed = int(L('seed'))
    faults = L('faults_json')
    if faults.strip():
        json.loads(faults)          # fail fast on malformed JSON
    starts = L('starts_json')
    lead = 0.03
    wave = float(L('wave_seconds'))
    max_s = float(L('max_seconds'))
    gui = _b(L('gui'))
    viewer = L('viewer') if gui else 'none'
    run_dir = L('log_dir') or os.path.expanduser(f'~/swarm_sim_logs/v4_n{n}_seed{seed}')
    # camera field of view (fov87): hfov_deg = along world x (image width), fov_y_deg = along world y (image height,
    # the line axis); square pixels, so the image size follows from the two angles (58 x 87 deg -> 720 x 1232 px)
    from swarm_v4.params import sim_camera_image
    hfov = float(L('hfov_deg'))
    fov_y = float(L('fov_y_deg'))
    img_w, img_h = sim_camera_image(hfov, fov_y, int(L('image_width')))
    cam_aspect = img_h / img_w
    camera_mode = L('camera_mode').strip().lower()      # rgbd (default, unchanged pipeline) | rgb (RGB-only pipeline)
    if camera_mode not in ('rgbd', 'rgb'):
        raise ValueError(f"camera_mode must be 'rgbd' or 'rgb' (got {camera_mode!r})")
    rgb = camera_mode == 'rgb'
    # per-drone clock offsets (seconds): one value for all drones, or a comma list with one per drone
    clock_offsets = [float(x) for x in L('drone_clock_offset_s').split(',') if x.strip()] or [0.0]
    # The v4 plant is the /clock source (simulated time advances only with physics steps, so host stalls pause the
    # simulation instead of looking like 2 s sensor dropouts). Every other node runs on that clock.
    common = {'drone_ids': ids, 'use_sim_time': True}
    # drone / mission parameters (speeds, wave, rotation, takeoff, landing, PID): one YAML for executive, supervisor
    # and controller. '' = chosen from the drone count (resolved and validated here so a typo fails now)
    from swarm_v4.params import load_params, sim_params_path, arena_box
    from swarm_v4.params import config_file, sim_camera_height, geofence_half
    pf = L('params_file')
    # physics (2026-12-06, tag gzdefault, on request): Gazebo (DART) is the DEFAULT; physics:=plant = our own 6-DoF plant.
    # Without Gazebo Harmonic's Python bindings (gz.sim8; setup_new_pc.sh / docker do not install them) fall back to
    # the plant with a warning instead of crashing the plant node.
    physics = L('physics').strip().lower()
    physics_note = ''
    if physics == 'gazebo':
        try:
            import gz.sim8  # noqa: F401
        except Exception as e:  # noqa: BLE001
            physics = 'plant'
            physics_note = (f'WARNING physics:=gazebo needs Gazebo Harmonic (python3 gz.sim8, not importable: {e}); '
                            f'using physics:=plant instead. Install: sudo apt install gz-harmonic')
    gz_default = (physics == 'gazebo' and not pf.strip()
                  and not os.environ.get('SWARM_PARAMS_FILE', '').strip())
    if gz_default and n <= 4:
        gzp = config_file('sim_mission_gazebo.yaml')       # Gazebo mode: x/y gains tuned for its rotor drag (simfast)
        pf = str(gzp) if gzp is not None else pf
    params = load_params(sim_params_path(n, pf))
    if gz_default and n > 4 and config_file('sim_mission_gazebo.yaml') is not None:
        # Gazebo mode, 5-10 drones: the Gazebo gains on the scaled arena -> a small generated file in the run folder
        os.makedirs(run_dir, exist_ok=True)
        gen = os.path.join(run_dir, f'sim_params_gazebo_n{n}.yaml')
        g = params.get('geofence') or {}
        a = params['arena']
        with open(gen, 'w') as fh:
            lines = [f'# generated by v4_mission.launch.py: physics:=gazebo, {n} drones',
                     f'base: {config_file("sim_mission_gazebo.yaml")}',
                     f'arena: {{size_x_m: {a["size_x_m"]}, size_y_m: {a["size_y_m"]}}}']
            if g:
                lines.append(f'geofence: {{half_x_m: {g["half_x_m"]}, half_y_m: {g["half_y_m"]}}}')
            acq = (params.get('formation') or {}).get('acquisition_speed_mps')
            if acq is not None:
                lines.append(f'formation: {{acquisition_speed_mps: {acq}}}')
            fh.write(chr(10).join(lines) + chr(10))
        params = load_params(gen)
    params_file = os.path.abspath(params['_path'])
    box = arena_box(params) or (3.0, 3.0)                 # no arena section = the built-in 6 x 6 m arena
    # overhead camera: '' = automatic (3.05 m fixed for 1-4 drones; 5-10 drones raised until the whole fence is in view;
    # params.sim_camera_height)
    cam_txt = L('camera_height_m').strip()
    cam_h = float(cam_txt) if cam_txt else sim_camera_height(params, hfov, cam_aspect, n_drones=n)
    fx, fy = geofence_half(params)
    start_line = (f'simulation: {n} drone{"" if n == 1 else "s"}, params {os.path.basename(params_file)} '
                  f'(arena {2 * box[0]:.1f} x {2 * box[1]:.1f} m)')
    start_line2 = (f'geofence x +-{fx:.2f} m, y +-{fy:.2f} m, ceiling {box[2] if len(box) > 2 else 0:.2f} m | overhead camera '
                   f'{cam_h:.2f} m ({cam_h / 0.3048:.1f} ft){" (auto)" if not cam_txt else ""}, '
                   f'fov {hfov:g} (x) x {fov_y:g} (y) deg, {img_w} x {img_h} px | physics {physics}')

    # end of the simulation (2026-12-06, tag autoexit): with exit_on_end (default) the executive exits EXIT_DELAY_S
    # after MISSION_END + its report, and its exit shuts the whole launch down (every node gets SIGINT: the logger
    # writes summary.txt / index.txt, the plant closes Gazebo). exit_on_end:=false = stay open until Ctrl-C (old).
    exit_on_end = _b(L('exit_on_end'))
    executive = Node(package='swarm_v4', executable='v4_executive_node', name='swarm_v4_executive', output='screen',
                     parameters=[{**common, 'tasks': tasks, 'wave_seconds': wave, 'max_seconds': max_s,
                                  'command_delay_s': lead,
                                  'camera_height_m': cam_h, 'hfov_deg': hfov, 'image_width': img_w, 'image_height': img_h,
                                  'report_dir': run_dir,
                                  'faults_json': faults, 'params_file': params_file, 'planner_process': True,
                                  'exit_after_done_s': EXIT_DELAY_S if exit_on_end else -1.0,
                                  **({'preflight_max_sigma_m': 0.04, 'planner_sigma_axes': 'xy'} if rgb else {})}])
    nodes = [
        LogInfo(msg=start_line),
        LogInfo(msg=start_line2),
        *([LogInfo(msg=physics_note)] if physics_note else []),
        Node(package='swarm_v4', executable='v4_plant_node', name='swarm_v4_plant', output='screen',
             parameters=[{**common, 'use_sim_time': False, 'seed': seed,
                          'real_time_factor': rtf, 'starts_json': starts, 'params_file': params_file,
                          'faults_json': faults, 'viewer': viewer,
                          'show_paths': show_paths, 'trail_len': trail_len,
                          'vision_pacing': parse_bool(L('vision_pacing')),
                          'vision_max_lag_s': float(L('vision_max_lag_s')),
                          'camera_latency_s': float(L('camera_latency_s')),
                          'link_delay_s': float(L('link_delay_s')), 'link_jitter_s': float(L('link_jitter_s')),
                          'link_loss_prob': float(L('link_loss_prob')),
                          'mass_scale': float(L('mass_scale')), 'hover_rc_bias': float(L('hover_rc_bias')),
                          'motor_tau_scale': float(L('motor_tau_scale')),
                          'wind_x': float(L('wind_x')), 'wind_y': float(L('wind_y')),
                          'baro_report_sigma_m': float(L('baro_report_sigma_m')),
                          'heading_zero': _b(L('heading_zero')),
                          'drone_clock_offset_s': clock_offsets, 'camera_height_m': cam_h, 'hfov_deg': hfov,
                          'camera_aspect': cam_aspect,
                          'gust_sd_mps': float(L('gust_sd_mps')),
                          'realism': _b(L('realism')), 'realism_file': L('realism_file'),
                          'physics': physics}]),
        # GCS <-> drone clock synchronisation: must report `synced` before the executive starts the mission
        Node(package='swarm_v4', executable='clock_sync_node', name='swarm_clock_sync', output='screen',
             parameters=[common]),
        Node(package='swarm_v4', executable='v4_rgbd_camera_node', name='swarm_v4_rgbd_camera', output='screen',
             parameters=[{**common, 'seed': seed, 'camera_hz': float(L('camera_hz')), 'camera_height_m': cam_h,
                          'latency_s': float(L('camera_latency_s')), 'latency_jitter_s': 0.0,  # zero-latency camera (emulates per-drone parallel capture)
                          'hfov_deg': hfov, 'width': img_w, 'height': img_h,
                          # extrinsics from the white tape square on the arena edge (tag tapecal; 'tiles' = old way)
                          'calibration_target': L('calibration_target'), 'tape_half_x_m': float(box[0]),
                          'tape_half_y_m': float(box[1]), 'tape_width_m': float(L('tape_width_m')),
                          'render_workers': int(L('render_workers')),
                          'hide_camera': _b(L('hide_camera')), 'faults_json': faults,
                          'realism': _b(L('realism')), 'realism_file': L('realism_file')}]),
        # camera_mode:=rgbd (default) -> the RGB-D perception + estimator, exactly as before.
        # camera_mode:=rgb            -> RGB-only perception (colour image, no depth) + ray/range/baro estimator.
        # Both publish the same detections / estimated_state / estimator_health topics.
        *(([Node(package='swarm_v4', executable='v4_rgb_perception_node', name='swarm_v4_rgb_perception',
                 output='screen', parameters=[{**common, 'faults_json': faults}]),
            Node(package='swarm_v4', executable='rgb_estimator_node', name='swarm_gcs_rgb', output='screen',
                 parameters=[{**common, 'command_delay_s': lead}])]) if rgb else
          ([Node(package='swarm_v4', executable='v4_perception_node', name='swarm_v4_perception', output='screen',
                 parameters=[{**common, 'faults_json': faults}]),
            Node(package='swarm_v4', executable='estimator_node', name='swarm_gcs_v4', output='screen',
                 parameters=[{**common, 'command_delay_s': lead, 'v4_mode': True,
                              'ready_max_xy_age_s': 0.25, 'ready_max_z_age_s': 0.25}])])),
        executive,
        Node(package='swarm_v4', executable='v4_supervisor_node', name='swarm_v4_supervisor', output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'params_file': params_file}]),
        # v4 executive builds the controller with flight_ready forced True and no source-age gate: the core's own
        # phase-dependent sigma / packet-age limits (HOLD/LAND accept a coasting estimator) are the gate.
        Node(package='swarm_v4', executable='controller_node', name='swarm_cascaded_controller',
             output='screen',
             parameters=[{**common, 'command_delay_s': lead, 'enable_preview': True, 'require_flight_ready': False,
                          'require_source_ages': False, 'max_xy_observation_age_s': 2.5,
                          'max_z_observation_age_s': 2.5, 'max_estimator_age_s': 0.15, 'max_reference_age_s': 0.12,
                          'max_heading_age_s': 0.15, 'hover_rc_preflight_placeholder': 1500.0, 'rc_per_rad': 350.0,
                          'rc_per_mps2_thrust': 75.0, 'fallback_hover_on_block': True, 'params_file': params_file,
                          'tick_on_estimate': _b(L('tick_on_estimate')),
                          'compute_deadline_s': float(L('compute_deadline_s')),
                          **({'max_sigma_m': 0.05, 'sigma_axes': 'xy'} if rgb else {})}]),
        Node(package='swarm_v4', executable='metrics_node', name='swarm_bench_metrics', output='screen',
             parameters=[common]),
    ]
    if _b(L('log')):
        cfg = dict(pipeline='v4', drones=n, tasks=tasks, seed=seed, wave_seconds=wave, max_seconds=max_s,
                   faults=faults, starts=starts, hide_camera=_b(L('hide_camera')), camera_hz=float(L('camera_hz')),
                   link_delay_s=float(L('link_delay_s')), link_jitter_s=float(L('link_jitter_s')),
                   link_loss_prob=float(L('link_loss_prob')), simulator='v4_rigid_body', viewer=viewer, camera_mode=camera_mode,
                   command_delay_s=lead, params_file=params_file, physics=physics)
        nodes.insert(0, Node(package='swarm_v4', executable='logger_node', name='swarm_sim_logger',
                             output='screen', parameters=[{**common, 'run_dir': run_dir,
                                                           'config_json': json.dumps(cfg)}]))
    if rtf > 0.5 and parse_bool(L('vision_pacing')):
        nodes.insert(0, LogInfo(msg=(
            f'speed {rtf:g}x requested: this is an UPPER BOUND. The simulation clock waits for the python RGB-D '
            f'pipeline (vision pacing) so results stay valid; the achieved speed is printed by the plant and reported '
            f'as achieved_real_time_factor in /swarm/plant_status.')))
    elif rtf > 0.5:
        nodes.insert(0, LogInfo(msg=(
            f'WARNING speed {rtf:g}x with vision_pacing:=false: the RGB-D pipeline will lag in simulated time and the '
            f'mission will likely hold/land (measured: 1x aborted, 2x never took off). Re-enable vision_pacing.')))
    if path_markers:
        nodes.append(Node(package='swarm_v4', executable='v4_path_viz_node', name='swarm_v4_path_viz', output='screen',
                          parameters=[{**common, 'trail_len': max(trail_len, 300)}]))
    if _b(L('rviz')):
        from ament_index_python.packages import get_package_share_directory
        rv = os.path.join(get_package_share_directory('swarm_v4'), 'rviz', 'v4_mission.rviz')
        nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rv], output='log',
                          parameters=[{'use_sim_time': True}]))
    if _b(L('image_view')):
        nodes.append(Node(package='rqt_image_view', executable='rqt_image_view', name='overlay_view',
                          arguments=['/camera/rgbd/overlay'], output='log'))
    if exit_on_end:
        nodes.append(RegisterEventHandler(OnProcessExit(target_action=executive, on_exit=[
            LogInfo(msg='mission executive finished: shutting the simulation down (exit_on_end:=false keeps it open)'),
            EmitEvent(event=Shutdown(reason='mission ended'))])))
    return nodes


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        # ~12 Python processes + render workers: one BLAS/OpenMP thread each (OpenBLAS worker threads busy-spin
        # and steal cores from the real-time loops; the matrices here are tiny)
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('OMP_NUM_THREADS', '1'),
        SetEnvironmentVariable('MKL_NUM_THREADS', '1'),
        # Fast DDS with a 32 MB shared-memory segment for the 8.6 MB camera frames (22 -> 13 ms per frame between
        # processes, simfast 2026-12-05). Simulation launch only; a FASTRTPS_DEFAULT_PROFILES_FILE you set yourself wins.
        *([SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', _SHM_PROFILE)]
          if _SHM_PROFILE and not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE') else []),
        A('drones', default_value='4', description=f'{MIN_DRONES}..{MAX_DRONES} drones'),
        A('speed', default_value='',
          description='simulation speed relative to real time: 0.5x, 1x, 1.5x, 2x (0.05x..2x). Empty = use real_time_factor. '
                      'Faster than the machine can render is allowed: it just runs slower (see achieved_real_time_factor '
                      'in /swarm/plant_status and the warning in the log)'),
        A('vision_pacing', default_value='true',
          description='simulated time waits for the python RGB-D pipeline so its latency never exceeds '
                      'camera_latency_s + vision_max_lag_s (keeps any --speed valid). false = old free-running clock'),
        A('vision_max_lag_s', default_value='0.04',
          description='vision pacing budget: max simulated seconds the clock may run ahead of a frame still being '
                      'processed. 0.04 matches the latency of the validated 0.5x runs; 0.06 let a 10-drone circle reach '
                      'a near-collision at 1x'),
        A('show_paths', default_value='true',
          description='PyBullet window: draw desired path (dark line + ball) and actual path (bright line) per drone'),
        A('trail_len', default_value='150', description='how many path segments each trail keeps (PyBullet window)'),
        A('path_markers', default_value='',
          description='publish /swarm/viz/paths (desired vs actual) for RViz. Empty = on when rviz:=true'),
        A('task', default_value='line', description='line (default, as on hardware) | circle | both (circle then line) | comma list'),
        A('wave_seconds', default_value='18.0', description='travelling-wave duration per formation (18 s = 3 cycles, as on hardware)'),
        A('params_file', default_value='',
          description='drone/mission parameter YAML (speeds, wave amplitude/period/wavelength, rotation, takeoff, '
                      'landing, PID). Empty = env SWARM_PARAMS_FILE, else config/mission.yaml for 1-4 drones and '
                      'config/sim_scaling_n6.yaml / _n8.yaml / sim_scaling.yaml (4.5 / 6.0 / 7.5 m arenas) for 5-6 / 7-8 / 9-10'),
        A('seed', default_value='3', description='random ground layout + noise seed (same layout as run.py --seed)'),
        A('starts_json', default_value='', description='explicit ground layout, e.g. "[[-1,-1],[1,-1],[-1,1],[1,1]]"'),
        A('max_seconds', default_value='180.0', description='mission time limit after MISSION_START (then land)'),
        A('faults_json', default_value='', description='v4 fault list, e.g. \'[{"kind":"marker_occlusion","drone":"D2","t0":20,"t1":20.5}]\''),
        A('hide_camera', default_value='false', description='anti-leak test: camera dark, mission must refuse to arm'),
        A('camera_hz', default_value='20.0', description='RGB-D frame rate'),
        A('real_time_factor', default_value='1.0',
          description='requested simulated s per wall s (same as speed:=, which wins if given). 1.0 = real time. With '
                      'vision_pacing (default) this is an upper bound: the clock waits for the python RGB-D pipeline '
                      '(~60-100 ms wall per frame), so the achieved speed may be lower (~0.7x measured) but stays valid'),
        A('camera_latency_s', default_value='0.0',  # was 0.055; set to 0 to emulate parallel per-drone processing
          description='capture->delivery latency of the simulated camera (v4 SensorTiming: 55 ms); compute time is a '
                      'floor. Measured capture->detection age: /swarm/perception/status capture_to_detection_ms_*'),
        A('camera_mode', default_value='rgbd', choices=['rgbd', 'rgb'],
          description='rgbd = depth-camera pipeline (default, unchanged); rgb = RGB-only camera (e.g. Logitech C920): '
                      'ray + marker-size range + barometer estimator, depth image never used'),
        A('camera_height_m', default_value='',
          description='overhead camera height [m]; empty = automatic: 3.05 m (10 ft) fixed for 1-4 drones (3 x 3 m; '
                      'sees x +-1.03 / y +-1.76 m at the wave top), raised with the arena for 5-10 drones so the whole '
                      'geofence stays in view (params.sim_camera_height)'),
        A('hfov_deg', default_value='58.0',
          description='camera field of view along world x = image width [deg] (fov87: 58, was 100)'),
        A('fov_y_deg', default_value='87.0',
          description='camera field of view along world y = image height [deg], the axis the line is formed on (87)'),
        A('exit_on_end', default_value='true',
          description='true = the simulation shuts itself down ~3 s after the mission ends (report written, logs '
                      'closed); false = it stays open until Ctrl-C (the old behaviour)'),
        A('calibration_target', default_value='tape', choices=['tape', 'tiles'],
          description='camera extrinsic calibration: tape = the white tape square on the arena edge only (no floor '
                      'tiles in the image, like the real rig; default since 2026-12-06); tiles = the old 8 floor ArUco tiles'),
        A('tape_width_m', default_value='0.05', description='width of the simulated floor tape [m]'),
        A('image_width', default_value='720',
          description='image width [px] along world x; the height follows from the two angles (720 -> 1232)'),
        A('render_workers', default_value='4', description='renderer processes (one frame ~60 ms)'),
        A('link_delay_s', default_value='0.03'), A('link_jitter_s', default_value='0.01'),
        A('link_loss_prob', default_value='0.0'),
        A('mass_scale', default_value='1.0'), A('hover_rc_bias', default_value='0.0'),
        A('motor_tau_scale', default_value='1.0'),
        A('baro_report_sigma_m', default_value='0.04', description='baro 1-sigma the GCS fuses with (executive: 0.04 m)'),
        A('heading_zero', default_value='false', description='feed heading 0 like executive.py (yaw not estimated)'),
        A('drone_clock_offset_s', default_value='0.0',
          description='simulated drone clock offset(s) in seconds, e.g. "0.5" or "0.5,-0.2,1.0,0.0": tests that the GCS '
                      'synchronises its clock with the drones before take-off'),
        A('tick_on_estimate', default_value='true',
          description='controller steps when the estimator batch arrives (v4: estimate->command in one tick)'),
        A('realism', default_value='true',
          description='real-drone effects in the plant/camera (config/sim_realism.yaml: battery, ground effect, '
                      'per-drone differences, downwash, room air, Wi-Fi drops, camera). false = the old ideal plant'),
        A('realism_file', default_value='', description='realism YAML; empty = config/sim_realism.yaml'),
        A('physics', default_value='gazebo', choices=['plant', 'gazebo'],
          description='gazebo = Gazebo (DART) rigid-body physics with floor/drone collisions, stepped in lockstep '
                      '(DEFAULT since 2026-12-06; falls back to plant if Gazebo Harmonic is not installed); with gui the '
                      'Gazebo window shows that physics world. plant = our own 6-DoF plant (the old default)'),
        A('wind_x', default_value='0.0'), A('wind_y', default_value='0.0'), A('gust_sd_mps', default_value='0.0'),
        A('compute_deadline_s', default_value='0.035', description='controller tick compute deadline'),
        A('gui', default_value='true', description='3-D viewer window'),
        A('viewer', default_value='gazebo', choices=['none', 'pybullet', 'pybullet-direct', 'gazebo', 'gazebo-direct'],
          description='3-D window (render only; with physics:=gazebo the Gazebo window is the physics world itself). '
                      'gazebo = Gazebo Harmonic window, '
                      'gazebo-direct = Gazebo server without a window'),
        A('rviz', default_value='false', description='also start RViz with the v4 layout'),
        A('image_view', default_value='false', description='rqt_image_view on the detection overlay'),
        A('log', default_value='true'),
        A('log_dir', default_value='', description='run folder (default ~/swarm_sim_logs/v4_n<N>_seed<S>)'),
        OpaqueFunction(function=_start)])
