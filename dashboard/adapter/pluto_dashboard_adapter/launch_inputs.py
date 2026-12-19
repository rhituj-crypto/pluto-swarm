"""Validate the dashboard's simulation inputs and turn them into one `ros2 launch swarm_v4 v4_mission.launch.py` call.

Every rule comes from the repo, not from this file:
  * drone count     -> swarm_v4.swarm_size.check_drone_count (same as the launch)
  * speed           -> swarm_v4.run_options.parse_speed       (same as the launch)
  * task            -> the launch's task rule (hover | circle | line | both | comma list)
  * scenario        -> tools/scenario.py problems() (same validator as run_scenario.sh)
  * effective config-> swarm_v4.params loaders, choosing the params file exactly like the launch does
"""
from __future__ import annotations

import copy
import json
import math
import os
import time
from dataclasses import dataclass, field

from . import repo  # noqa: F401  (sets sys.path)
from swarm_v4.params import arena_box, config_file, geofence_half, load_params, sim_camera_height, sim_params_path
from swarm_v4.run_options import MAX_SPEED, MIN_SPEED, parse_speed
from swarm_v4.swarm_size import MAX_DRONES, MIN_DRONES, check_drone_count
import scenario as scenario_tool  # tools/scenario.py

LAUNCH_PACKAGE = 'swarm_v4'
LAUNCH_FILE = 'v4_mission.launch.py'
FORMATIONS = ('circle', 'line', 'both', 'hover')
WAVE_MIN_S, WAVE_MAX_S = 1.0, 120.0     # the launch's max_seconds (180 s after MISSION_START) must still fit the run
SEED_MAX = 2**31 - 1
DEFAULTS = {'formation': 'circle', 'drones': 4, 'waveSeconds': 18.0, 'seed': 3, 'speed': '1x', 'scenario': None}
HFOV_DEG, FOV_Y_DEG = 58.0, 87.0          # launch defaults hfov_deg / fov_y_deg


class InputError(ValueError):
    """Invalid dashboard input; .errors lists every problem found."""

    def __init__(self, errors):
        super().__init__('; '.join(errors))
        self.errors = list(errors)


@dataclass
class LaunchPlan:
    run_id: str
    argv: list
    run_dir: str
    config: dict                       # what the user asked for (normalised)
    effective: dict                    # arena, geofence, wave ... from the params file the launch will use
    faults: list = field(default_factory=list)
    warnings: list = field(default_factory=list)


def scenario_options() -> list:
    """Scenario picker entries from scenarios/*.json (invalid files are listed with their problems, not hidden)."""
    out = []
    for name in scenario_tool.names():
        try:
            sc = scenario_tool.load(name)
        except (SystemExit, ValueError, OSError) as e:      # load() raises SystemExit for an unknown name
            out.append({'name': name, 'valid': False, 'problems': [str(e)]})
            continue
        probs = scenario_tool.problems(sc, name)
        out.append({
            'name': name, 'valid': not probs, 'problems': probs,
            'category': sc.get('category'), 'description': sc.get('description'),
            'drones': sc.get('drones'), 'task': sc.get('task'), 'waveSeconds': sc.get('wave_seconds'),
            'seed': sc.get('seed'), 'faults': sc.get('faults', []), 'launchArgs': sc.get('launch_args', {}),
        })
    return out


def options() -> dict:
    return {
        'defaults': DEFAULTS,
        'formations': list(FORMATIONS),
        'drones': {'min': MIN_DRONES, 'max': MAX_DRONES},
        'waveSeconds': {'min': WAVE_MIN_S, 'max': WAVE_MAX_S},
        'speed': {'min': MIN_SPEED, 'max': MAX_SPEED},
        'seedMax': SEED_MAX,
        'scenarios': scenario_options(),
    }


def _gazebo_importable() -> bool:
    try:
        import gz.sim8  # noqa: F401
        return True
    except Exception:  # noqa: BLE001  (same test as the launch file)
        return False


def effective_config(n: int, physics: str = 'gazebo', gazebo_available: bool | None = None) -> dict:
    """Arena, geofence, hover, wave, rotation and formation values of the params file the launch will load.
    Mirrors v4_mission.launch.py: physics gazebo (default) falls back to plant without gz.sim8; gazebo with 1-4 drones
    uses sim_mission_gazebo.yaml; otherwise sim_params_path(n). (Gazebo 5-10 drones: the launch writes a generated
    file whose arena/geofence come from the same scaled file, so these values are unchanged.)"""
    if gazebo_available is None:
        gazebo_available = _gazebo_importable()
    phys = physics if (physics != 'gazebo' or gazebo_available) else 'plant'
    path = sim_params_path(n, '')
    if phys == 'gazebo' and n <= 4 and not os.environ.get('SWARM_PARAMS_FILE', '').strip():
        gz = config_file('sim_mission_gazebo.yaml')
        path = str(gz) if gz is not None else path
    p = load_params(path)
    box = arena_box(p) or (3.0, 3.0, 2.0)
    fx, fy = geofence_half(p)
    fo = p.get('formation') or {}
    circle = fo.get('circle') or {}
    line = fo.get('line') or {}
    wave = p.get('wave') or {}
    rot = p.get('rotation') or {}
    flight = p.get('flight') or {}
    aspect = math.tan(math.radians(FOV_Y_DEG) / 2) / math.tan(math.radians(HFOV_DEG) / 2)
    return {
        'paramsFile': os.path.relpath(p['_path'], repo.REPO_ROOT).replace(os.sep, '/'),
        'physics': phys,
        'arena': {'halfXM': box[0], 'halfYM': box[1], 'maxZM': box[2] if len(box) > 2 else 2.0},
        'geofence': {'halfXM': fx, 'halfYM': fy},
        'hoverHeightM': float(flight.get('hover_height_m', 1.0)),
        'wave': {'amplitudeM': float(wave.get('amplitude_m', 0.2)), 'periodS': float(wave.get('period_s', 6.0)),
                 'wavelengths': float(wave.get('wavelengths_across_formation', 1))},
        'rotation': {'periodS': float(rot['period_s']) if rot.get('period_s') else None},
        'circle': {'radiusM': float(circle.get('radius_m', 0.85)), 'centerXY': list(circle.get('center_xy', [0.0, 0.0]))},
        'line': {'axis': line.get('axis', 'y'), 'centerXY': list(line.get('center_xy', [0.0, 0.0])),
                 'spacingM': float(fo.get('spacing_m', 0.75))},
        'cameraHeightM': sim_camera_height(p, HFOV_DEG, aspect, n_drones=n),
    }


def _num(raw, name, errors, cast=float):
    try:
        v = cast(raw)
    except (TypeError, ValueError):
        errors.append(f'{name}: {raw!r} is not a number')
        return None
    if isinstance(v, float) and not math.isfinite(v):
        errors.append(f'{name}: must be finite')
        return None
    return v


def build_plan(req: dict, *, run_root: str | None = None, now: float | None = None,
               gazebo_available: bool | None = None) -> LaunchPlan:
    """Validate a start request and build the launch command. Raises InputError with every problem."""
    req = {**DEFAULTS, **{k: v for k, v in (req or {}).items() if v is not None or k == 'scenario'}}
    errors, warnings = [], []
    unknown = set(req) - set(DEFAULTS)
    if unknown:
        errors.append(f'unknown field(s): {", ".join(sorted(unknown))}')

    formation = str(req['formation']).strip().lower()
    tasks = ['circle', 'line'] if formation == 'both' else [t.strip() for t in formation.split(',') if t.strip()]
    if tasks != ['hover'] and (not tasks or any(t not in ('circle', 'line') for t in tasks)):
        errors.append('formation must be circle, line, both (circle then line), hover, or a comma list such as line,circle')

    n = None
    raw_n = _num(req['drones'], 'drones', errors, float)
    if raw_n is not None:
        try:
            n = check_drone_count(int(raw_n) if raw_n == int(raw_n) else raw_n, 'drones')
        except ValueError as e:
            errors.append(str(e))
    if n is not None and tasks == ['hover'] and n != 1:
        warnings.append('hover flies each drone on its own spot; circle or line is the formation demo')

    wave = _num(req['waveSeconds'], 'waveSeconds', errors)
    if wave is not None and not WAVE_MIN_S <= wave <= WAVE_MAX_S:
        errors.append(f'waveSeconds must be within {WAVE_MIN_S:g}..{WAVE_MAX_S:g} s (got {wave:g})')

    seed = _num(req['seed'], 'seed', errors, float)
    if seed is not None:
        if seed != int(seed) or not 0 <= seed <= SEED_MAX:
            errors.append(f'seed must be an integer 0..{SEED_MAX}')
        seed = int(seed)

    speed = None
    try:
        speed = parse_speed(req['speed'])
    except ValueError as e:
        errors.append(str(e))

    faults, launch_args, sc_name = [], {}, req.get('scenario') or None
    if sc_name:
        names = scenario_tool.names()
        if sc_name not in names:
            errors.append(f'unknown scenario {sc_name!r} (not in scenarios/)')
        else:
            sc = scenario_tool.load(sc_name)
            # same validator as run_scenario.sh, applied to the drone count / task actually being launched
            trial = copy.deepcopy(sc)
            if n is not None:
                trial['drones'] = n
            trial['task'] = formation if tasks != ['hover'] else sc['task']
            errors.extend(f'scenario {sc_name}: {p}' for p in scenario_tool.problems(trial, sc_name))
            faults = sc.get('faults', [])
            launch_args = sc.get('launch_args', {})
            ref = {'drones': sc['drones'], 'formation': sc['task'], 'waveSeconds': sc['wave_seconds'], 'seed': sc['seed']}
            mine = {'drones': n, 'formation': formation, 'waveSeconds': wave, 'seed': seed}
            diff = [k for k in ref if mine[k] is not None and str(mine[k]) != str(ref[k]) and
                    not (k == 'waveSeconds' and float(mine[k]) == float(ref[k]))]
            if faults and diff:
                warnings.append(f'scenario {sc_name} timed its faults for {ref}; changed: {", ".join(diff)}. '
                                f'Fault times are seconds after MISSION_START and may miss the wave.')
    if errors:
        raise InputError(errors)

    now = time.time() if now is None else now
    stamp = time.strftime('%Y%m%d_%H%M%S', time.localtime(now))
    run_id = f'dash_{stamp}_{n}drones_{formation.replace(",", "-")}_seed{seed}' + (f'_{sc_name}' if sc_name else '')
    run_dir = os.path.join(run_root or repo.SIM_LOG_DIR, run_id)
    argv = ['ros2', 'launch', LAUNCH_PACKAGE, LAUNCH_FILE,
            f'drones:={n}', f'task:={formation}', f'wave_seconds:={wave:g}', f'seed:={seed}', f'speed:={speed:g}x',
            'gui:=false', 'rviz:=false', 'image_view:=false', 'exit_on_end:=true', f'log_dir:={run_dir}']
    if faults:
        argv.append('faults_json:=' + json.dumps(faults, separators=(',', ':')))
    for k, v in launch_args.items():
        argv.append(f'{k}:={scenario_tool.fmt(v)}')
    config = {'formation': formation, 'tasks': tasks, 'drones': n, 'droneIds': [f'D{i + 1}' for i in range(n)],
              'waveSeconds': wave, 'seed': seed, 'speed': speed, 'scenario': sc_name, 'faults': faults,
              'launchArgs': launch_args}
    return LaunchPlan(run_id=run_id, argv=argv, run_dir=run_dir, config=config,
                      effective=effective_config(n, gazebo_available=gazebo_available), faults=faults, warnings=warnings)
