"""`ros2 run swarm_v4 v4_standalone ...` = the v4 zip's run.py (pure Python, no ROS nodes involved).

Same modes and flags as standalone_v4/run.py:
  --mode mission       v4 RGB-D mission (default): random ground layout -> ... -> landing, deterministic sim clock
  --mode nominal       swarm_v4.simulation.offline_bench
  --mode headon        swarm_v4.simulation.recovery_stress
  --mode planner       swarm_v4.planner.simulate
  --mode estimator     swarm_v4.state_layer.simulate
  --mode vision-ground swarm_v4.simulation.ground_vision_audit
  --mode full-flight   LEGACY v3 path (regression baseline only)
Extra: --faults '<json list>' for mission mode (same fault dictionaries as MissionConfig.faults).
"""
import argparse
import json


def main(argv=None):
    p = argparse.ArgumentParser(description='Pluto swarm v4 standalone simulator (no ROS)')
    p.add_argument('--mode', choices=('mission', 'nominal', 'headon', 'planner', 'estimator', 'vision-ground',
                                      'full-flight'), default='mission')
    p.add_argument('--drones', type=int, default=4)
    p.add_argument('--task', choices=('circle', 'line', 'both'), default='circle')
    p.add_argument('--schedule', choices=('parallel', 'sequential'), default='parallel')
    p.add_argument('--seconds', type=float, default=60.)
    p.add_argument('--wave-seconds', dest='wave_seconds', type=float, default=10.0)
    p.add_argument('--mission-out', dest='mission_out', type=str, default=None)
    p.add_argument('--seed', type=int, default=22)
    p.add_argument('--faults', type=str, default='', help='JSON list of v4 fault dicts (mission mode)')
    p.add_argument('--hide-camera', action='store_true', help='anti-leak test (mission mode)')
    p.add_argument('--full-report', action='store_true', help='print the whole mission report')
    p.add_argument('--relative-speed', type=float, default=.30)
    p.add_argument('--trace-file', type=str, default=None)
    p.add_argument('--vision-out', type=str, default='vision_audit_outputs')
    p.add_argument('--camera-height', type=float, default=5.0)
    p.add_argument('--camera-hfov', type=float, default=100.0)
    p.add_argument('--marker-side', type=float, default=.16)
    p.add_argument('--plant-params', default=None)
    a = p.parse_args(argv)
    from swarm_v4.swarm_size import MIN_DRONES, MAX_DRONES
    if not MIN_DRONES <= a.drones <= MAX_DRONES:
        p.error(f'--drones must be between {MIN_DRONES} and {MAX_DRONES}')
    if a.seconds <= 0:
        p.error('--seconds must be positive')
    import swarm_v4.simulation  # noqa: F401  (installs the OpenCV aruco adapter)
    if a.mode == 'mission':
        from swarm_v4.mission.executive import Mission, MissionConfig
        tasks = ('circle', 'line') if a.task == 'both' else (a.task,)
        faults = tuple(json.loads(a.faults)) if a.faults.strip() else ()
        cfg = MissionConfig(n=a.drones, tasks=tasks, seed=a.seed, wave_s=a.wave_seconds, max_seconds=a.seconds,
                            out_dir=a.mission_out, save_images=a.mission_out is not None, faults=faults,
                            hide_camera=a.hide_camera)
        result = Mission(cfg).run()
        if not a.full_report:
            keep = ('outcome', 'stop_reason', 'sim_seconds', 'min_true_center_separation_m', 'body_contact_ticks_lt_0p20m',
                    'clearance_violation_ticks_lt_0p36m', 'mean_tracking_error_m', 'mean_estimation_error_m',
                    'controller_emergency_ticks', 'hard_landings', 'phase_seconds', 'timing_ms', 'events')
            result = {k: result[k] for k in keep if k in result}
    elif a.mode == 'full-flight':
        from swarm_v4.simulation.integrated_flight import run
        result = run(n=a.drones, task=a.task, seconds=a.seconds, seed=a.seed, output_dir='full_flight_outputs',
                     camera_hfov=a.camera_hfov, camera_height=a.camera_height, plant_parameters_path=a.plant_params)
    elif a.mode == 'nominal':
        from swarm_v4.simulation.offline_bench import simulate
        result = simulate(n=a.drones, task=a.task, seconds=a.seconds, seed=a.seed, acquisition_schedule=a.schedule)
    elif a.mode == 'headon':
        from swarm_v4.simulation.recovery_stress import run
        result = run(drones=a.drones, task=a.task, seconds=a.seconds, relative_speed=a.relative_speed,
                     schedule=a.schedule, trace_file=a.trace_file)
    elif a.mode == 'planner':
        from swarm_v4.planner.simulate import run
        result = run(n=a.drones, task=a.task, duration=a.seconds, seed=a.seed)
    elif a.mode == 'vision-ground':
        from swarm_v4.simulation.ground_vision_audit import audit
        from swarm_v4.simulation.marker_vision import CameraConfig
        result = audit(n=a.drones, task=a.task, seed=a.seed, output_dir=a.vision_out,
                       camera=CameraConfig(camera_z_m=a.camera_height, horizontal_fov_deg=a.camera_hfov,
                                           marker_side_m=a.marker_side))
    else:
        from swarm_v4.state_layer.simulate import run
        result = run()
    print(json.dumps(result, indent=2, default=str))


if __name__ == '__main__':
    main()
