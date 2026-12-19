"""Loads config/mission.yaml: the ONE file holding the important drone / mission parameters.

WHAT THIS FILE DOES:
  Reads the YAML (friendly names + units, see the file's comments) and turns it into keyword overrides for the
  dataclasses the code already uses:
      planner_overrides()     -> planner.models.PlannerConfig   (speed limits, hover height, formation, wave, rotation)
      controller_overrides()  -> controller.core.Config         (PID gains, speed/accel/tilt limits, yaw)
      supervisor_overrides()  -> controller.supervisor.SupervisorConfig (landing, perception loss, failsafe)
      takeoff()               -> executive climb speed / acceleration / stagger
  The SAME file feeds the ROS nodes (v4_executive_node, v4_supervisor_node, controller_node) and the offline
  mission (mission/executive.py), so they cannot drift apart.

WHICH FILE:
  1. an explicit path (ROS parameter / launch argument `params_file:=/path/x.yaml`)
  2. environment variable SWARM_PARAMS_FILE
  3. the source tree's src/swarm_v4/config/mission.yaml (edits take effect without rebuilding)
  4. the installed share/swarm_v4/config/mission.yaml
  No file found -> {} (the dataclass defaults are used).

SHARED VALUES:
  A file may start with `base: other.yaml` (path relative to that file). The base is loaded first and the including file
  is merged over it, key by key; everything it does not mention is inherited (example: sim_scaling.yaml).

  Unknown sections/keys raise ValueError naming the key: a typo must never be silently ignored.
"""
from __future__ import annotations

import math
import os
from pathlib import Path

FILE_NAME = 'mission.yaml'
ENV_VAR = 'SWARM_PARAMS_FILE'

# section -> allowed keys (None = value may be null)
# takeoff keys added 2026-12-03 (tag lift4): key -> (min, max, unit)
_TAKEOFF_LIFT4 = {
    'floor_assist_rearm_below_m': (0.0, 0.20, 'm'),
    'floor_push_max_rc': (0.0, 120.0, 'RC counts'),
    'floor_push_rate_rc_s': (5.0, 200.0, 'RC counts/s'),
    'full_down_windup_above_m': (0.0, 0.50, 'm'),
    'floor_push_below_m': (0.05, 0.60, 'm'),      # 2026-12-04 tag pushA: floor push works up to this height
    'floor_push_delay_s': (0.0, 3.0, 's'),        # ... after the drone has been stuck this long
}

SCHEMA = {
    # optional: the (taped) floor of the test site (origin = its centre) and the height limit. Absent = the built-in 6 m
    # arena. Without a `geofence` section the x/y flight limits are the arena edge.
    'arena': {'size_x_m', 'size_y_m', 'max_height_m'},
    # optional: x/y flight limits +-half_x_m / +-half_y_m (planner, controller, supervisor) instead of the arena edge.
    # Needs `arena`, which keeps setting the z limits and the preflight start area.
    'geofence': {'half_x_m', 'half_y_m'},
    'flight': {'max_speed_mps', 'max_accel_xy_mps2', 'max_accel_z_mps2', 'max_accel_z_down_mps2', 'max_tilt_deg',
               'hover_height_m',
               'max_position_sigma_m'},
    'formation': {'spacing_m', 'slot_margin_m', 'acquisition_speed_mps', 'acquisition_accel_mps2',
                  'acquisition_schedule', 'safety_early_margin_m', 'recovery_hold_height',
                  'line_angle_deg', 'line_center_xy', 'min_circle_radius_m', 'tracking_pause_m',
                  'settle_tol_m', 'settle_speed_m_s',
                  'line', 'circle'},      # per-task sub-sections, see FORMATION_SUB
    'wave': {'amplitude_m', 'period_s', 'wavelengths_across_formation', 'ramp_s', 'z_lead_s', 'phase_sync'},
    'rotation': {'period_s', 'angular_velocity_radps', 'ramp_s'},
    'takeoff': {'climb_speed_mps', 'climb_accel_mps2', 'stagger_s', 'ground_effect_rc', 'command_smoothing_s',
                'base_offset_rc', 'relift_push_rc', 'floor_row_free_below_m', 'floor_assist_rc',
                'floor_assist_rearm_below_m', 'floor_push_max_rc', 'floor_push_rate_rc_s', 'ground_effect_fold',
                'full_down_windup_above_m', 'floor_push_below_m', 'floor_push_delay_s'},
    'landing': {'sink_mps', 'touchdown_sink_mps', 'slowdown_height_m', 'start_ramp_s', 'max_lead_m',
                'touchdown_height_m', 'touchdown_speed_mps', 'touchdown_dwell_s',
                'style', 'descent_mps', 'descent_accel_mps2', 'touchdown_after_s', 'touchdown_vz_mps',
                'touchdown_max_height_m', 'timeout_s'},     # 2026-12-04 tag fwland: firmware-style landing
    'pid': {'pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd', 'derivative_filter_tau_s', 'outer_hz',
            'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp', 'yaw_rate_max_radps', 'sink_catch_kv'},
    'perception_loss': {'coast_s', 'hold_gap_s', 'lost_gap_s', 'hold_timeout_s'},
    # 2026-11-30: ONE number for the closest two drones may ever get (centre to centre, metres). Sets the controller's
    # hard (tier-1) clearance, its comfort (tier-0) clearance = this + SEP_COMFORT_PAD_M, the supervisor's HOLD limit
    # and the planner's physical separation / planning clearance. Absent = the built-in values (0.36 / 0.42 m).
    # Optional per-layer overrides (2026-11-30): the controller / supervisor distances can be set below the planner's
    # min_separation_m, so the drones may come closer in flight WITHOUT shrinking the planned formation:
    #   controller_comfort_base_m  tier-0 base: repulsion starts at base + 3 sigma_pair (+ speed buffer)
    #   controller_hard_base_m     tier-1 base: stronger repulsion at base + 1 sigma_pair
    #   supervisor_hold_xy_m       SEPARATION_BREACH HOLD below this horizontal distance (vertical radius unchanged)
    'separation': {'min_separation_m', 'controller_comfort_base_m', 'controller_hard_base_m', 'supervisor_hold_xy_m'},
    # optional: how far inside the arena edge every drone must stand before take-off (start area = arena half size - inset)
    'preflight': {'start_inset_x_m', 'start_inset_y_m', 'max_sigma_m', 'ground_tol_m', 'timeout_s',
                  'controller_max_sigma_m'},
    # 2026-12-04 (tag mvyaml): executive timing / gates (were literals in v4_executive_node.py), see MISSION_TIMING_SPEC
    'mission_timing': {'takeoff_identity', 'takeoff_timeout', 'takeoff_altitude_band_m', 'settle', 'settle_timeout',
                       'transition', 'camera_view_buffer_frac'},
    # 2026-12-04 (tag mvyaml): controller node input-age limits (were literals in hardware_mission.launch.py)
    'controller_timing': {'max_xy_observation_age_s', 'max_z_observation_age_s', 'max_estimator_age_s',
                          'max_reference_age_s', 'compute_deadline_s', 'require_source_ages'},
    # v5 supervisor failsafes (names = SupervisorConfig field names; see the YAML comments)
    'failsafe': {'link_loss_hold_s', 'link_loss_land_s', 'keepout_base_m', 'land_column_min_xy_m', 'block_hold_s',
                 'block_land_s', 'open_loop_max_s', 'thrust_margin_mps2', 'alt_deficit_m', 'batt_warn_v',
                 'batt_land_v', 'rtt_hold_s', 'rtt_land_s', 'acquire_timeout_s', 'max_airborne_s', 'min_flying',
                 'jump_m', 'max_sigma_m'},
}


# formation.line / formation.circle: sub-section key -> PlannerConfig field (line.axis: x = 0, y = 90 or an angle in deg;
# circle.radius_m: nominal radius, grows automatically only if N drones need more room). start_gate = how close to its
# slot (tol_m) and how slow (speed_m_s) every drone must be before the wave starts.
FORMATION_SUB = {
    'line': {'axis': 'line_angle_deg', 'center_xy': 'line_center_xy',
             'start_gate': {'tol_m': 'settle_tol_m', 'speed_m_s': 'settle_speed_m_s'}},
    'circle': {'radius_m': 'min_circle_radius_m', 'center_xy': 'circle_center_xy',
               'start_gate': {'tol_m': 'circle_settle_tol_m', 'speed_m_s': 'circle_settle_speed_m_s'}},
}
LINE_AXIS_DEG = {'x': 0.0, 'y': 90.0}

PREFLIGHT_START_INSET_M = 0.30      # default of both preflight.start_inset_*_m keys

# 2026-12-04 (tag mvyaml): values that were literals in code. key -> (default, min, max) for numbers, (default, None)
# for true/false, or a sub-mapping of those. Defaults = the old literals (flight behaviour unchanged).
MISSION_TIMING_SPEC = {
    'takeoff_identity': {                  # IdentityMonitor (marker <-> drone check at lift-off)
        'tol_frac': (0.4, 0.05, 0.5),      # arm-to-rise tolerance = min(tol_max_s, tol_frac x stagger)
        'tol_max_s': (0.80, 0.05, 3.0),
        'rise_m': (0.15, 0.03, 0.50),
        'spurious_m': (0.15, 0.03, 0.50),
        'hold_s': (0.3, 0.0, 2.0),
        'baseline_n': (10, 1, 100),
        'no_rise_s': (15.0, 2.0, 60.0),
        'late_alone_ok': (True, None),
    },
    'takeoff_timeout': {                   # max(base_s + stagger x n, ramp + stagger x n + extra_s + per_drone_s x n)
        'base_s': (10.0, 3.0, 120.0),
        'extra_s': (12.0, 0.0, 120.0),
        'per_drone_s': (6.0, 0.0, 30.0),
    },
    'takeoff_altitude_band_m': (0.15, 0.03, 0.50),
    'settle': {                            # SETTLE -> PLAN: every drone this close to home at hover and this slow
        'speed_m_s': (0.14, 0.02, 0.50),
        'tol_m': (0.13, 0.03, 0.50),
        'dwell_s': (0.5, 0.0, 5.0),
    },
    'settle_timeout': {                    # > min_since_takeoff_s AND > base_s + per_drone_s x n after ALTITUDE_REACHED
        'min_since_takeoff_s': (25.0, 5.0, 300.0),
        'base_s': (15.0, 0.0, 300.0),
        'per_drone_s': (3.0, 0.0, 60.0),
    },
    'transition': {                        # between formations: wait until all are slow for dwell_s (max settle_timeout_s)
        'settle_timeout_s': (8.0, 0.5, 60.0),
        'dwell_s': (0.3, 0.0, 5.0),
    },
    'camera_view_buffer_frac': (0.7, 0.0, 3.0),   # planner camera bounds shrunk by this x marker side
}
CONTROLLER_TIMING_SPEC = {
    'max_xy_observation_age_s': (2.5, 0.05, 10.0),
    'max_z_observation_age_s': (2.5, 0.05, 10.0),
    'max_estimator_age_s': (0.15, 0.02, 1.0),
    'max_reference_age_s': (0.12, 0.02, 1.0),
    'compute_deadline_s': (0.035, 0.005, 0.2),
    'require_source_ages': (False, None),
}
# 2026-12-04 (tag fwland): firmware-style landing keys -> (default, min, max); style is 'profile' | 'firmware'
LANDING_FW_SPEC = {
    'style': ('firmware', None),       # default since 2026-12-04 (tag fwdefault)
    'descent_mps': (0.50, 0.05, 1.0),
    'descent_accel_mps2': (1.5, 0.1, 5.0),
    'touchdown_after_s': (2.0, 0.0, 10.0),
    'touchdown_vz_mps': (-0.08, -0.5, 0.2),
    'touchdown_max_height_m': (0.15, 0.03, 0.5),
    'timeout_s': (30.0, 5.0, 120.0),
}
PREFLIGHT_VALUES_SPEC = {
    'max_sigma_m': (0.06, 0.005, 0.30),
    'ground_tol_m': (0.15, 0.01, 0.50),
    'timeout_s': (8.0, 1.0, 60.0),
    'controller_max_sigma_m': (0.13, 0.01, 0.50),
}


def _spec_value(spec, v, path):
    if spec[1] is None:
        if not isinstance(v, bool):
            raise ValueError(f'{path} must be true or false, got {v!r}')
        return v
    d, lo, hi = spec
    if not (_num(v) and lo <= float(v) <= hi) or (isinstance(d, int) and not isinstance(d, bool) and int(v) != v):
        kind = 'a whole number' if isinstance(d, int) and not isinstance(d, bool) else 'a number'
        raise ValueError(f'{path} must be {kind} in {lo:g}..{hi:g}, got {v!r}')
    return int(v) if isinstance(d, int) and not isinstance(d, bool) else float(v)


def _spec_resolve(spec: dict, given: dict | None, path: str) -> dict:
    """Validated values with defaults filled in; unknown keys are errors."""
    given = given or {}
    if not isinstance(given, dict):
        raise ValueError(f'{path} must be a mapping')
    for k in given:
        if k not in spec:
            raise ValueError(f'unknown key {path}.{k} (allowed: {", ".join(sorted(spec))})')
    out = {}
    for k, sp in spec.items():
        if isinstance(sp, dict):
            out[k] = _spec_resolve(sp, given.get(k), f'{path}.{k}')
        else:
            out[k] = _spec_value(sp, given[k], f'{path}.{k}') if k in given else sp[0]
    return out


def mission_timing(p: dict) -> dict:
    """mission_timing with defaults (= the old literals of v4_executive_node.py)."""
    return _spec_resolve(MISSION_TIMING_SPEC, p.get('mission_timing'), 'mission_timing')


def controller_timing(p: dict) -> dict:
    """controller_timing with defaults (= the old literals of hardware_mission.launch.py)."""
    return _spec_resolve(CONTROLLER_TIMING_SPEC, p.get('controller_timing'), 'controller_timing')


def preflight_values(p: dict) -> dict:
    """preflight.max_sigma_m / ground_tol_m / timeout_s / controller_max_sigma_m with defaults (old launch defaults)."""
    pf = {k: v for k, v in (p.get('preflight') or {}).items() if k in PREFLIGHT_VALUES_SPEC}
    return _spec_resolve(PREFLIGHT_VALUES_SPEC, pf, 'preflight')


def timing_summary(p: dict) -> list:
    """One line per section with the effective values (start-up log)."""
    def flat(d, pre=''):
        out = []
        for k, v in d.items():
            out += flat(v, f'{pre}{k}.') if isinstance(v, dict) else [f'{pre}{k}={v:g}' if _num(v) else f'{pre}{k}={v}']
        return out
    return [f'{name}: ' + ' '.join(flat(fn(p))) for name, fn in
            (('mission_timing', mission_timing), ('controller_timing', controller_timing), ('preflight', preflight_values))]
PREFLIGHT_START_INSET_MAX_M = 0.60


# Simulation default files (launch/v4_mission.launch.py): the 3 x 3 m arena of mission.yaml holds at most 4 drones.
SIM_MISSION_FILE = 'sim_mission.yaml'   # = mission.yaml + gains tuned for the realistic sim plant (2026-12-05, simtune)
SIM_SCALING_FILE = 'sim_scaling.yaml'          # 9-10 drones, 7.5 x 7.5 m
# 2026-12-05 (tag scale): the simulated arena grows in steps with the drone count: (max drones, file)
SIM_SCALING_FILES = ((6, 'sim_scaling_n6.yaml'), (8, 'sim_scaling_n8.yaml'), (10, SIM_SCALING_FILE))
SIM_MISSION_MAX_DRONES = 4
# Simulated overhead camera: 10 ft above the 3 x 3 m arena, raised for bigger arenas (sim_camera_height).
SIM_CAMERA_MIN_HEIGHT_M = 3.048                # 10 ft
SIM_CAMERA_VIEW_MARGIN_M = 0.15                # fence edge -> image edge at the wave top
SIM_CAMERA_STEP_M = 0.05                       # heights rounded up to this (few distinct camera calibrations)
# 2026-12-06 (tag fov87, on request): simulated camera field of view 87 x 58 deg (D455-like). The 87 deg side lies along
# world y, the axis the drones form their line on (as the real camera, turned 90 deg); 58 deg along world x. Convention
# everywhere in the sim: image WIDTH = world x, so hfov_deg = 58 (x) and the image is portrait (720 x 1232 px).
SIM_CAMERA_FOV_X_DEG = 58.0                    # across the line (world x, image width)
SIM_CAMERA_FOV_Y_DEG = 87.0                    # along the line (world y, image height)
SIM_CAMERA_WIDTH_PX = 720                      # image width (world x); the height follows from the two angles
SIM_CAMERA_SMALL_SWARM_HEIGHT_M = 3.05         # 1-4 drones (3 x 3 m arena): fixed 10 ft, on request (fov87)
MAX_BASE_LEVELS = 4          # files in a `base:` chain, the first one included. 4 since 2026-12-06 (gzdefault fix): the
                             # launch's generated sim_params_gazebo_n<N>.yaml -> sim_mission_gazebo.yaml -> sim_mission.yaml
                             # -> mission.yaml (5-10 drones with physics:=gazebo, now the default) is 4 deep
# Simulated ground layouts are drawn in +-SPAWN_HALF_M (unchanged), cut to the start area minus SPAWN_MARGIN_M
# (position estimate noise at preflight).
SPAWN_HALF_M = 2.15
SPAWN_MARGIN_M = 0.05


def config_file(name: str) -> Path | None:
    """config/<name>: source tree first, then the installed share folder; None when it is in neither."""
    src = Path(__file__).resolve().parent.parent / 'config' / name
    if src.is_file():
        return src
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory('swarm_v4')) / 'config' / name
        if share.is_file():
            return share
    except Exception:  # not in a ROS environment / package not installed
        pass
    return None


def sim_params_path(n: int, explicit: str = '') -> str:
    """Params file of a simulation with n drones: explicit path, else SWARM_PARAMS_FILE, else by drone count."""
    if str(explicit).strip():
        return str(explicit).strip()
    env = os.environ.get(ENV_VAR, '').strip()
    if env:
        return env
    name = SIM_MISSION_FILE
    if int(n) > SIM_MISSION_MAX_DRONES:
        name = next((f for top, f in SIM_SCALING_FILES if int(n) <= top), SIM_SCALING_FILE)
    path = config_file(name)
    if path is None:
        raise FileNotFoundError(f'{name} not found; pass params_file:=/path')
    return str(path)


def sim_camera_aspect(fov_x_deg: float = SIM_CAMERA_FOV_X_DEG, fov_y_deg: float = SIM_CAMERA_FOV_Y_DEG) -> float:
    """Image height / width (= world y / world x) of a square-pixel camera with these two fields of view."""
    return math.tan(math.radians(fov_y_deg) / 2.0) / math.tan(math.radians(fov_x_deg) / 2.0)


def sim_camera_image(fov_x_deg: float = SIM_CAMERA_FOV_X_DEG, fov_y_deg: float = SIM_CAMERA_FOV_Y_DEG,
                     width_px: int = SIM_CAMERA_WIDTH_PX) -> tuple[int, int]:
    """(width, height) in pixels: width along world x, height (even) from the two angles. 58 x 87 deg -> 720 x 1232."""
    w = int(width_px)
    return w, int(round(w * sim_camera_aspect(fov_x_deg, fov_y_deg) / 2.0)) * 2


def sim_camera_height(p: dict, hfov_deg: float = SIM_CAMERA_FOV_X_DEG, aspect: float | None = None,
                      n_drones: int | None = None) -> float:
    """Height of the simulated overhead camera for params p.
    1-4 drones (n_drones <= SIM_MISSION_MAX_DRONES): fixed SIM_CAMERA_SMALL_SWARM_HEIGHT_M (3.05 m, 10 ft; fov87): with
    87 x 58 deg it sees x +-1.03 / y +-1.76 m at the wave top (1.20 m), so the x fence is NOT fully in view.
    Otherwise (n_drones None or > 4): at least 10 ft, and high enough that the whole geofence (x and y) is inside the
    image at the top of the wave (hover + amplitude) with SIM_CAMERA_VIEW_MARGIN_M to spare.
    hfov_deg = field of view along world x (image width); aspect = image height / width (None = sim_camera_aspect()).
    87 x 58 deg: 4.5 m -> 5.55 m; 6 m -> 6.90; 7.5 m -> 8.25 (was 3.90 / 4.75 / 5.60 with 100 deg 4:3)."""
    if n_drones is not None and int(n_drones) <= SIM_MISSION_MAX_DRONES:
        return SIM_CAMERA_SMALL_SWARM_HEIGHT_M
    if aspect is None:
        aspect = sim_camera_aspect()
    th = math.tan(math.radians(hfov_deg) / 2.0)
    tv = th * aspect
    hx, hy = geofence_half(p)
    flight = p.get('flight') or {}
    wave = p.get('wave') or {}
    top = float(flight.get('hover_height_m', 1.0)) + float(wave.get('amplitude_m', 0.2))
    m = SIM_CAMERA_VIEW_MARGIN_M
    need = top + max((hx + m) / th, (hy + m) / tv)
    return round(max(SIM_CAMERA_MIN_HEIGHT_M, math.ceil(need / SIM_CAMERA_STEP_M - 1e-9) * SIM_CAMERA_STEP_M), 3)


def geofence_half(p: dict) -> tuple[float, float]:
    """(half x, half y) of the x/y flight limits: the geofence section, else the arena, else the planner default."""
    g = p.get('geofence') or {}
    box = arena_box(p)
    if g.get('half_x_m') is not None and g.get('half_y_m') is not None:
        return float(g['half_x_m']), float(g['half_y_m'])
    if box is not None:
        return box[0], box[1]
    from swarm_v4.planner.models import PlannerConfig
    return PlannerConfig.x_max, PlannerConfig.y_max


def default_path() -> Path | None:
    env = os.environ.get(ENV_VAR, '').strip()
    if env:
        return Path(env)
    return config_file(FILE_NAME)


def load_params(path: str | os.PathLike | None = None) -> dict:
    """Parsed and validated YAML as {section: {key: value}}, merged over its `base:` file(s). Empty path -> default_path().
    '_path' = the file itself, '_base_paths' = its bases, nearest first."""
    p = Path(path) if path not in (None, '') else default_path()
    if p is None:
        return {}
    if not p.is_file():
        raise FileNotFoundError(f'drone params file not found: {p}')
    data, bases = _load_merged(p, [])
    data['_path'] = str(p)
    data['_base_paths'] = bases
    return data


def _load_merged(p: Path, chain: list) -> tuple[dict, list]:
    """(sections of file p merged over its bases, paths of the bases). chain = resolved files that led here."""
    import yaml

    chain = chain + [p.resolve()]
    with open(p) as f:
        data = yaml.safe_load(f) or {}
    base = None
    if isinstance(data, dict) and 'base' in data:
        data = dict(data)
        base = data.pop('base')
        if not (isinstance(base, str) and base.strip()):
            raise ValueError(f'{p}: base must be the path of a params file, got {base!r}')
    validate(data, str(p))               # the file's own mistakes, reported with its own name
    data = {k: dict(v or {}) for k, v in data.items()}
    if base is None:
        return data, []
    bp = p.parent / base.strip()
    if bp.resolve() in chain:
        raise ValueError(f'{p}: base cycle: ' + ' -> '.join(q.name for q in chain + [bp.resolve()]))
    if len(chain) >= MAX_BASE_LEVELS:
        raise ValueError(f'{p}: more than {MAX_BASE_LEVELS} levels of base files: '
                         + ' -> '.join(q.name for q in chain + [bp.resolve()]))
    if not bp.is_file():
        raise FileNotFoundError(f'{p}: base file not found: {bp}')
    below, bases = _load_merged(bp, chain)
    merged = _deep_merge(below, data)
    validate(merged, f'{p} (merged over {bp.name})')
    return merged, [str(bp)] + bases


def _deep_merge(base: dict, child: dict) -> dict:
    """New dict: child over base; mappings are merged key by key, everything else is replaced."""
    out = dict(base)
    for k, v in child.items():
        out[k] = _deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def validate(data: dict, where: str = 'params'):
    if not isinstance(data, dict):
        raise ValueError(f'{where}: top level must be a mapping of sections')
    for sec, body in data.items():
        if sec not in SCHEMA:
            raise ValueError(f'{where}: unknown section {sec!r} (allowed: {", ".join(sorted(SCHEMA))})')
        if body is None:
            continue
        if not isinstance(body, dict):
            raise ValueError(f'{where}: section {sec!r} must be a mapping')
        for k, v in body.items():
            if k not in SCHEMA[sec]:
                raise ValueError(f'{where}: unknown key {sec}.{k} (allowed: {", ".join(sorted(SCHEMA[sec]))})')
            if sec == 'formation' and k in FORMATION_SUB:
                formation_task_overrides(body, k, f'{where}: ')
            elif k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
                if not (isinstance(v, (list, tuple)) and len(v) == 3 and all(_num(x) for x in v)):
                    raise ValueError(f'{where}: {sec}.{k} must be a list [x, y, z] of numbers, got {v!r}')
            elif k == 'ground_effect_rc':
                _check_ground_effect(v, f'{where}: {sec}.{k}')
            elif sec == 'takeoff' and k == 'base_offset_rc':
                if not (_num(v) and -60.0 <= float(v) <= 0.0):
                    raise ValueError(f'{where}: takeoff.base_offset_rc must be a number in -60..0 RC counts, got {v!r}')
            elif sec == 'pid' and k == 'sink_catch_kv':
                if not (_num(v) and 0.0 <= float(v) <= 3.0):
                    raise ValueError(f'{where}: pid.sink_catch_kv must be a number in 0..3, got {v!r}')
            elif sec == 'takeoff' and k == 'relift_push_rc':
                if not (_num(v) and 0.0 <= float(v) <= 80.0):
                    raise ValueError(f'{where}: takeoff.relift_push_rc must be a number in 0..80 RC counts, got {v!r}')
            elif sec == 'takeoff' and k == 'floor_assist_rc':
                if not (_num(v) and 0.0 <= float(v) <= 40.0):
                    raise ValueError(f'{where}: takeoff.floor_assist_rc must be a number in 0..40 RC counts, got {v!r}')
            elif sec == 'takeoff' and k in _TAKEOFF_LIFT4:      # tag lift4 (2026-12-03)
                lo, hi, unit = _TAKEOFF_LIFT4[k]
                if not (_num(v) and lo <= float(v) <= hi):
                    raise ValueError(f'{where}: takeoff.{k} must be a number in {lo:g}..{hi:g} {unit}, got {v!r}')
            elif sec == 'takeoff' and k == 'ground_effect_fold':
                if not isinstance(v, bool):
                    raise ValueError(f'{where}: takeoff.ground_effect_fold must be true or false, got {v!r}')
            elif sec == 'takeoff' and k == 'floor_row_free_below_m':
                if not (_num(v) and 0.0 <= float(v) <= 0.60):
                    raise ValueError(f'{where}: takeoff.floor_row_free_below_m must be a number in 0..0.60 m, got {v!r}')
            elif sec == 'mission_timing':
                sp = MISSION_TIMING_SPEC[k]
                (_spec_resolve(sp, v, f'{where}: mission_timing.{k}') if isinstance(sp, dict)
                 else _spec_value(sp, v, f'{where}: mission_timing.{k}'))
            elif sec == 'landing' and k in LANDING_FW_SPEC:
                if k == 'style':
                    if v not in ('profile', 'firmware'):
                        raise ValueError(f"{where}: landing.style must be 'profile' or 'firmware', got {v!r}")
                else:
                    _spec_value(LANDING_FW_SPEC[k], v, f'{where}: landing.{k}')
            elif sec == 'controller_timing':
                _spec_value(CONTROLLER_TIMING_SPEC[k], v, f'{where}: controller_timing.{k}')
            elif sec == 'preflight' and k in PREFLIGHT_VALUES_SPEC:
                _spec_value(PREFLIGHT_VALUES_SPEC[k], v, f'{where}: preflight.{k}')
            elif sec == 'preflight':
                _check_start_inset(k, v, f'{where}: ')
            elif sec == 'geofence':
                _check_geofence_half(k, v, f'{where}: ')
            elif k == 'acquisition_schedule':
                if v not in ('parallel', 'sequential'):
                    raise ValueError(f'{where}: {sec}.{k} must be parallel or sequential')
            elif k == 'settle_tol_m':
                if not (_num(v) and 0.05 <= float(v) <= 0.30):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.05..0.30 m, got {v!r}')
            elif k == 'settle_speed_m_s':
                if not (_num(v) and 0.05 <= float(v) <= 0.40):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.05..0.40 m/s, got {v!r}')
            elif k == 'tracking_pause_m':
                if not (_num(v) and 0.10 <= float(v) <= 0.50):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0.10..0.50 m, got {v!r}')
            elif k == 'min_circle_radius_m':
                if not (_num(v) and 0.0 <= float(v) <= 1.5):
                    raise ValueError(f'{where}: {sec}.{k} must be a number in 0..1.5 m, got {v!r}')
            elif k == 'line_center_xy':
                if not (isinstance(v, (list, tuple)) and len(v) == 2 and all(_num(x) for x in v)):
                    raise ValueError(f'{where}: {sec}.{k} must be [x, y] in metres, got {v!r}')
            elif k in ('recovery_hold_height', 'phase_sync'):   # phase_sync: wave section (tag phasesyncoff)
                if not isinstance(v, bool):
                    raise ValueError(f'{where}: {sec}.{k} must be true or false, got {v!r}')
            elif v is None and k in ('angular_velocity_radps', 'acquisition_speed_mps', 'acquisition_accel_mps2', 'min_flying'):
                continue
            elif not _num(v):
                raise ValueError(f'{where}: {sec}.{k} must be a number, got {v!r}')
            elif k == 'command_smoothing_s' and not 0.0 <= v <= 0.5:
                raise ValueError(f'{where}: {sec}.{k} must be in 0.0..0.5 s (0 = off), got {v!r}')
            elif k == 'max_accel_z_down_mps2' and not 0.1 <= v <= 3.0:
                raise ValueError(f'{where}: {sec}.{k} must be in 0.1..3.0 m/s^2 (a positive downward limit), got {v!r}')


def _check_ground_effect(v, where):
    """[[z_m, rc_counts], ...]: z strictly increasing in 0..1 m, counts in -150..0, the last one 0 (no offset above)."""
    ok = isinstance(v, (list, tuple)) and len(v) >= 1 and all(
        isinstance(p, (list, tuple)) and len(p) == 2 and _num(p[0]) and _num(p[1]) for p in v)
    if ok:
        zs, rs = [float(p[0]) for p in v], [float(p[1]) for p in v]
        ok = (all(0.0 <= z <= 1.0 for z in zs) and all(b > a for a, b in zip(zs, zs[1:]))
              and all(-150.0 <= r <= 0.0 for r in rs) and rs[-1] == 0.0)
    if not ok:
        raise ValueError(f'{where} must be [[z_m, rc_counts], ...] with z increasing in 0..1 m, counts in -150..0 and '
                         f'the last count 0, got {v!r}')


def formation_task_overrides(fo: dict, task: str, where: str = '') -> dict:
    """PlannerConfig fields from formation.<task> ('line' or 'circle'), validated. A setting given both here and as an old
    flat formation key is an error (it would be unclear which one wins)."""
    def mapping(v, path, allowed):
        if not isinstance(v, dict):
            raise ValueError(f'{where}{path} must be a mapping, got {v!r}')
        for key in v:
            if key not in allowed:
                raise ValueError(f'{where}unknown key {path}.{key} (allowed: {", ".join(sorted(allowed))})')

    def number(v, path, lo, hi, unit):
        if not (_num(v) and lo <= float(v) <= hi):
            raise ValueError(f'{where}{path} must be a number in {lo:g}..{hi:g} {unit}, got {v!r}')
        return float(v)

    sub, names, path = fo.get(task), FORMATION_SUB[task], f'formation.{task}'
    if sub is None:
        return {}
    mapping(sub, path, names)
    out = {}
    for k, v in sub.items():
        if k == 'axis':
            if not (isinstance(v, str) and v in LINE_AXIS_DEG or _num(v)):
                raise ValueError(f'{where}{path}.axis must be x, y or an angle in degrees, got {v!r}')
            out[names[k]] = LINE_AXIS_DEG[v] if isinstance(v, str) else float(v)
        elif k == 'center_xy':
            if not (isinstance(v, (list, tuple)) and len(v) == 2 and all(_num(x) for x in v)):
                raise ValueError(f'{where}{path}.center_xy must be [x, y] in metres, got {v!r}')
            out[names[k]] = tuple(float(x) for x in v)
        elif k == 'radius_m':
            out[names[k]] = number(v, f'{path}.radius_m', 0.0, 1.5, 'm')
        else:                                       # start_gate: same ranges as the flat settle_* keys
            mapping(v, f'{path}.start_gate', names[k])
            for g, x in v.items():
                hi, unit = (0.30, 'm') if g == 'tol_m' else (0.40, 'm/s')
                out[names[k][g]] = number(x, f'{path}.start_gate.{g}', 0.05, hi, unit)
    both = sorted(f for f in out if fo.get(f) is not None)
    if both:
        raise ValueError(f'{where}{path} and the flat key formation.{both[0]} set the same value; keep only one')
    return out


def _check_start_inset(k, v, where=''):
    if not (_num(v) and 0.0 <= float(v) <= PREFLIGHT_START_INSET_MAX_M):
        raise ValueError(f'{where}preflight.{k} must be a number in 0.0..{PREFLIGHT_START_INSET_MAX_M:.2f} m, got {v!r}')


def _check_geofence_half(k, v, where=''):
    if not (_num(v) and 0.5 <= float(v) <= 5.0):
        raise ValueError(f'{where}geofence.{k} must be a number in 0.5..5.0 m, got {v!r}')


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _put(out, d, key, field, conv=float):
    if key in d and d[key] is not None:
        out[field] = conv(d[key])


# PlannerConfig.boundary_margin / z_min: the built-in controller geofence (+-2.78 m, 0.42..2.18 m) and supervisor
# area are the built-in planner arena (+-3 m, 0.2..2.4 m) shrunk by these. An `arena:` section keeps that relation.
ARENA_BOUNDARY_MARGIN_M = 0.22
# 2026-12-01: the in-flight x/y geofence (controller, supervisor area, planner inside()) sits ON the arena edge: a fixed
# 3 x 3 m fence on the 3 x 3 m floor. Was 0.22 (= ARENA_BOUNDARY_MARGIN_M -> +-1.28 m). z limits still use the margin.
ARENA_FENCE_XY_INSET_M = 0.0
ARENA_Z_MIN_M = 0.20


def arena_box(p: dict):
    """(half x, half y, max height) from the optional `arena` section, or None when it is absent."""
    a = p.get('arena') or {}
    if not a:
        return None
    missing = [k for k in ('size_x_m', 'size_y_m', 'max_height_m') if a.get(k) is None]
    if missing:
        raise ValueError(f'arena: needs size_x_m, size_y_m and max_height_m (missing: {", ".join(missing)})')
    sx, sy, zmax = float(a['size_x_m']), float(a['size_y_m']), float(a['max_height_m'])
    if min(sx, sy) < 1.0 or not 0.8 <= zmax <= 20.0:
        raise ValueError('arena: size_x_m / size_y_m must be >= 1 m and max_height_m within 0.8..20 m')
    return sx / 2.0, sy / 2.0, zmax


def flight_box(p: dict):
    """(half x, half y, max height) of the flight limits: x/y from `geofence` when present, else the arena edge; the height
    always from `arena`. None when neither section is present."""
    box = arena_box(p)
    g = p.get('geofence') or {}
    if not g:
        return box
    if box is None:
        raise ValueError('geofence: needs an arena section (it sets the height limits and the start area)')
    half = []
    for k in ('half_x_m', 'half_y_m'):
        _check_geofence_half(k, g.get(k))
        half.append(float(g[k]))
    return half[0], half[1], box[2]


SEP_COMFORT_PAD_M = 0.0    # controller tier-0 uses the same base distance; its 3-sigma term (~0.19 m on hardware) is the comfort
SEP_PLANNING_PAD_M = 0.12  # planner clearance >= minimum + runtime gate pad 0.06 + 3 sigma at 1.2 cm + 1 cm


def min_separation(p: dict) -> float | None:
    v = (p.get('separation') or {}).get('min_separation_m')
    if v is None:
        return None
    v = float(v)
    if not 0.30 <= v <= 1.50:
        raise ValueError(f'separation.min_separation_m must be 0.30..1.50 m, got {v}')
    return v


def layer_separations(p: dict) -> tuple[float | None, float | None, float | None]:
    """(controller comfort base, controller hard base, supervisor HOLD xy) from the optional per-layer keys.

    Each absent key falls back to min_separation_m's derivation (None here). They may only LOWER the in-flight limits
    below the planner's minimum (the planner never uses them), and must keep the layers ordered:
    supervisor HOLD <= controller hard base <= controller comfort base <= min_separation_m."""
    s = p.get('separation') or {}
    sep = min_separation(p)
    vals = []
    for k in ('controller_comfort_base_m', 'controller_hard_base_m', 'supervisor_hold_xy_m'):
        v = s.get(k)
        if v is not None:
            v = float(v)
            if not 0.25 <= v <= 1.50:
                raise ValueError(f'separation.{k} must be 0.25..1.50 m, got {v}')
            if sep is not None and v > sep:
                raise ValueError(f'separation.{k} ({v}) must not exceed min_separation_m ({sep})')
        vals.append(v)
    comfort, hard, hold = vals
    if comfort is not None and hard is not None and hard > comfort:
        raise ValueError(f'separation.controller_hard_base_m ({hard}) must not exceed controller_comfort_base_m ({comfort})')
    if hold is not None and hard is not None and hold > hard:
        raise ValueError(f'separation.supervisor_hold_xy_m ({hold}) must not exceed controller_hard_base_m ({hard})')
    return comfort, hard, hold


def planner_overrides(p: dict) -> dict:
    """PlannerConfig keyword overrides."""
    out = {}
    sep = min_separation(p)
    if sep is not None:
        out.update(physical_sep_m=sep, planning_clearance_m=max(0.50, sep + SEP_PLANNING_PAD_M))
    box = flight_box(p)
    if box is not None:
        hx, hy, zmax = box
        # x/y limit = the geofence (default: the arena edge itself), not inset; z keeps boundary_margin (0.42..2.00 m).
        # Formation slots stay inset (geometry: boundary_margin + slot_margin_m).
        out.update(x_min=-hx, x_max=hx, y_min=-hy, y_max=hy, z_max=zmax, boundary_margin_xy=ARENA_FENCE_XY_INSET_M)
    fl, fo, wv, ro = (p.get(s, {}) for s in ('flight', 'formation', 'wave', 'rotation'))
    _put(out, fl, 'max_speed_mps', 'velocity_max')
    _put(out, fl, 'max_accel_xy_mps2', 'accel_max')
    _put(out, fl, 'hover_height_m', 'hover_z')
    _put(out, fl, 'max_position_sigma_m', 'max_sigma_m')       # planner refuses to plan above this (PLAN_FAILED)
    _put(out, fo, 'spacing_m', 'nominal_spacing')
    _put(out, fo, 'slot_margin_m', 'slot_margin_m')
    _put(out, fo, 'safety_early_margin_m', 'safety_early_margin_m')
    _put(out, fo, 'acquisition_schedule', 'acquisition_schedule', str)
    for task in FORMATION_SUB:                 # formation.line / formation.circle (the flat keys below still work)
        out.update(formation_task_overrides(fo, task))
    if fo.get('line_angle_deg') is not None:   # fixed line pose, 0 = along world x, 90 = along y: no angle / centre search
        out['line_angle_deg'] = float(fo['line_angle_deg'])
    if fo.get('min_circle_radius_m') is not None:   # nominal circle radius (lower bound for the auto radius)
        out['min_circle_radius_m'] = float(fo['min_circle_radius_m'])
    for k in ('settle_tol_m', 'settle_speed_m_s'):   # 2026-12-02 (tag gate): ACQUIRE -> WAVE start condition (hardware)
        if fo.get(k) is not None:
            out[k] = float(fo[k])
    if fo.get('tracking_pause_m') is not None:   # 2026-12-02 (tag m1pause): ACQUIRE -> RECOVERY when a drone is this far off
        out['tracking_pause_m'] = float(fo['tracking_pause_m'])
    if fo.get('line_center_xy') is not None:
        out['line_center_xy'] = tuple(float(v) for v in fo['line_center_xy'])
    if 'recovery_hold_height' in fo:          # 2026-12-01: RECOVERY brake keeps the planned height (hardware)
        out['recovery_hold_z'] = bool(fo['recovery_hold_height'])
    for key, field in (('acquisition_speed_mps', 'acquisition_velocity_max'),
                       ('acquisition_accel_mps2', 'acquisition_accel_max')):
        if key in fo:
            out[field] = None if fo[key] is None else float(fo[key])
    _put(out, wv, 'amplitude_m', 'wave_amplitude')
    _put(out, wv, 'period_s', 'wave_period_s')
    _put(out, wv, 'wavelengths_across_formation', 'wave_cycles')
    _put(out, wv, 'ramp_s', 'wave_ramp_s')
    _put(out, wv, 'z_lead_s', 'wave_z_lead_s')   # 2026-12-03 (tag wavelead): height-loop lag compensation
    if wv.get('phase_sync') is not None:      # 2026-12-04 (tag phasesyncoff): per-drone wave clock correction on/off
        if not isinstance(wv['phase_sync'], bool):
            raise ValueError('wave.phase_sync must be true or false')
        out['enable_local_phase_sync'] = wv['phase_sync']
    _put(out, ro, 'period_s', 'rotation_period_s')
    if ro.get('angular_velocity_radps') is not None:  # angular velocity wins over the period
        w = float(ro['angular_velocity_radps'])
        if w <= 0:
            raise ValueError('rotation.angular_velocity_radps must be > 0 (use a large period_s for a slow spin)')
        out['rotation_period_s'] = 2 * math.pi / w
    _put(out, ro, 'ramp_s', 'rotation_ramp_s')
    return out


def controller_overrides(p: dict) -> dict:
    """controller.core.Config keyword overrides (numpy arrays for the per-axis gains)."""
    import numpy as np

    out = {}
    box = flight_box(p)
    if box is not None:      # x/y fence = geofence (default: arena edge); z = arena shrunk by the margin
        hx, hy, zmax = box
        m = ARENA_BOUNDARY_MARGIN_M
        f = ARENA_FENCE_XY_INSET_M
        out['min_xyz'] = (-hx + f, -hy + f, ARENA_Z_MIN_M + m)
        out['max_xyz'] = (hx - f, hy - f, zmax - m)
    fl, pid = p.get('flight', {}), p.get('pid', {})
    _put(out, fl, 'max_speed_mps', 'max_vel')
    _put(out, fl, 'max_accel_xy_mps2', 'max_accel_xy')
    _put(out, fl, 'max_accel_z_mps2', 'max_accel_z')
    _put(out, fl, 'max_accel_z_down_mps2', 'max_accel_z_down')
    if 'max_tilt_deg' in fl:
        out['max_tilt_rad'] = math.radians(float(fl['max_tilt_deg']))
    for k in ('pos_kp', 'pos_ki', 'vel_kp', 'vel_ki', 'vel_kd'):
        if k in pid:
            out[k] = np.array(pid[k], float)
    for k in ('derivative_filter_tau_s', 'outer_hz', 'int_accel_limit_xy', 'int_accel_limit_z', 'yaw_kp'):
        _put(out, pid, k, k)
    _put(out, pid, 'yaw_rate_max_radps', 'yaw_rate_max')
    sep = min_separation(p)
    if sep is not None:
        out.update(hard_sep=sep, nominal_sep=max(0.42, sep + SEP_COMFORT_PAD_M))
    comfort, hard, _ = layer_separations(p)
    if hard is not None:
        out['hard_sep'] = hard
    if comfort is not None:
        out['nominal_sep'] = comfort
    if out.get('hard_sep', 0.0) > out.get('nominal_sep', 1e9):    # keep tier-0 >= tier-1 when only one key is set
        out['hard_sep'] = out['nominal_sep']
    sm = (p.get('takeoff') or {}).get('command_smoothing_s')
    if sm is not None:
        out['takeoff_az_smoothing_s'] = float(sm)
    bo = (p.get('takeoff') or {}).get('base_offset_rc')
    if bo is not None:
        out['takeoff_base_offset_rc'] = float(bo)
    sc = (p.get('pid') or {}).get('sink_catch_kv')
    if sc is not None:
        out['sink_catch_kv'] = float(sc)
    rp = (p.get('takeoff') or {}).get('relift_push_rc')
    if rp is not None:
        out['relift_push_rc'] = float(rp)
    fa = (p.get('takeoff') or {}).get('floor_assist_rc')
    if fa is not None:
        out['floor_assist_rc'] = float(fa)
    fr = (p.get('takeoff') or {}).get('floor_row_free_below_m')
    if fr is not None:
        out['floor_row_free_below_m'] = float(fr)
    tk = p.get('takeoff') or {}
    for k, cfg_key in (('floor_assist_rearm_below_m', 'floor_assist_rearm_below_m'),
                       ('floor_push_max_rc', 'floor_push_max_rc'),
                       ('floor_push_rate_rc_s', 'floor_push_rate_rc_s'),
                       ('full_down_windup_above_m', 'takeoff_full_down_windup_above_m'),
                       ('floor_push_below_m', 'floor_push_below_m'), ('floor_push_delay_s', 'floor_push_delay_s')):
        if tk.get(k) is not None:
            out[cfg_key] = float(tk[k])
    if tk.get('ground_effect_fold') is not None:
        out['ground_effect_fold'] = bool(tk['ground_effect_fold'])
    ge =p.get('takeoff', {}).get('ground_effect_rc')
    if ge:
        out['ground_effect_rc'] = tuple((float(z), float(r)) for z, r in ge)
    return out


def supervisor_overrides(p: dict) -> dict:
    """controller.supervisor.SupervisorConfig keyword overrides."""
    out = {}
    box = flight_box(p)
    if box is not None:
        hx, hy, zmax = box
        f = ARENA_FENCE_XY_INSET_M      # operating area = geofence (default: arena edge)
        out['area'] = (-hx + f, hx - f, -hy + f, hy - f)
        out['z_range'] = (-0.10, zmax - 0.20)
    la, pl = p.get('landing', {}), p.get('perception_loss', {})
    _put(out, la, 'sink_mps', 'land_sink_mps')
    _put(out, la, 'touchdown_sink_mps', 'land_touchdown_sink_mps')
    _put(out, la, 'slowdown_height_m', 'land_slowdown_height_m')
    _put(out, la, 'start_ramp_s', 'land_start_ramp_s')
    _put(out, la, 'max_lead_m', 'land_max_lead_m')
    _put(out, la, 'touchdown_height_m', 'touchdown_z_m')
    _put(out, la, 'touchdown_speed_mps', 'touchdown_speed_mps')
    _put(out, la, 'touchdown_dwell_s', 'touchdown_dwell_s')
    for k, attr in (('descent_mps', 'land_fw_descent_mps'), ('descent_accel_mps2', 'land_fw_accel_mps2'),
                    ('touchdown_after_s', 'land_fw_touchdown_after_s'), ('touchdown_vz_mps', 'land_fw_touchdown_vz_mps'),
                    ('touchdown_max_height_m', 'land_fw_touchdown_max_z_m'), ('timeout_s', 'land_fw_timeout_s')):
        _put(out, la, k, attr)
    if la.get('style') is not None:
        out['land_style'] = str(la['style'])
    for k in ('coast_s', 'hold_gap_s', 'lost_gap_s', 'hold_timeout_s'):
        _put(out, pl, k, k)
    fs = p.get('failsafe', {}) or {}
    for k in sorted(SCHEMA['failsafe'] - {'min_flying'}):
        _put(out, fs, k, k)
    _put(out, fs, 'min_flying', 'min_flying', int)
    sep = min_separation(p)
    if sep is not None:
        out.update(hard_sep_m=sep, sep_r_z_m=max(0.50, sep))
    _, _, hold = layer_separations(p)
    if hold is not None:
        out['hard_sep_m'] = hold          # horizontal HOLD radius only; sep_r_z_m (vertical, downwash) is unchanged
    return out


def takeoff(p: dict, speed=0.30, accel=0.40, stagger=0.60) -> tuple[float, float, float]:
    """(climb speed m/s, climb acceleration m/s^2, stagger s); arguments are the fallbacks."""
    t = p.get('takeoff', {})
    v, a, s = float(t.get('climb_speed_mps', speed)), float(t.get('climb_accel_mps2', accel)), float(
        t.get('stagger_s', stagger))
    if v <= 0 or a <= 0 or s < 0:
        raise ValueError('takeoff: climb_speed_mps and climb_accel_mps2 must be > 0, stagger_s >= 0')
    return v, a, s


def preflight_start_insets(p: dict) -> tuple[float, float]:
    """(x, y) distance in metres from the arena edge to the preflight start area; 0.30 m for an absent key."""
    s = p.get('preflight') or {}
    out = []
    for k in ('start_inset_x_m', 'start_inset_y_m'):
        v = s.get(k, PREFLIGHT_START_INSET_M)
        _check_start_inset(k, v)
        out.append(float(v))
    return out[0], out[1]


def start_area(p: dict) -> tuple[float, float, float, float]:
    """(x0, x1, y0, y1) where the drones may stand at preflight: the ARENA (not the geofence) shrunk by the insets."""
    from swarm_v4.planner.models import PlannerConfig

    ix, iy = preflight_start_insets(p)
    box = arena_box(p)
    if box is None:       # no arena section: the planner's built-in arena
        x0, x1, y0, y1 = PlannerConfig.x_min, PlannerConfig.x_max, PlannerConfig.y_min, PlannerConfig.y_max
    else:
        x0, x1, y0, y1 = -box[0], box[0], -box[1], box[1]
    return x0 + ix, x1 - ix, y0 + iy, y1 - iy


def spawn_bounds(p: dict, half: float = SPAWN_HALF_M) -> tuple[float, float, float, float]:
    """(x0, x1, y0, y1) for simulated ground layouts: +-half, cut to start_area() so preflight accepts them."""
    x0, x1, y0, y1 = start_area(p)
    m = SPAWN_MARGIN_M
    return max(-half, x0 + m), min(half, x1 - m), max(-half, y0 + m), min(half, y1 - m)


# The mission's fixed planner choices that used to be hard-coded in both executives; the YAML overrides them.
MISSION_PLANNER_BASE = dict(acquisition_schedule='parallel', nominal_spacing=0.68, safety_early_margin_m=0.12,
                            acquisition_velocity_max=0.22, acquisition_accel_max=0.40, slot_margin_m=0.25)


def mission_planner_kwargs(p: dict, **extra) -> dict:
    """Keyword arguments for the mission's PlannerConfig: built-in mission base <- YAML <- explicit extras."""
    return {**MISSION_PLANNER_BASE, **planner_overrides(p), **extra}


# Share of the controller's vertical acceleration limit the wave FEEDFORWARD may use (the rest is feedback headroom).
WAVE_Z_ACCEL_SHARE = 0.8
DEFAULT_MAX_ACCEL_Z = 0.55  # controller.core.Config.max_accel_z


def check_mission(pcfg, tasks, p: dict | None = None) -> list[str]:
    """Start-up check of the wave (not mid-mission, when the planner would refuse to start it).

    Uses the TRUE peak speed/acceleration of the reference (planner.mission.nominal_wave_peaks). If only the
    amplitude ramp-up (wave.ramp_s) is too abrupt, the ramp is lengthened until the wave fits and a note is returned;
    if even the steady wave cannot be flown, a ValueError explains which value to change. Mutates pcfg.wave_ramp_s.
    """
    from swarm_v4.planner.mission import nominal_wave_peaks

    pcfg.check()
    notes = []
    if 'circle' in tasks and abs(pcfg.wave_cycles - round(pcfg.wave_cycles)) > 1e-9:
        raise ValueError(f'wave.wavelengths_across_formation={pcfg.wave_cycles:g}: the circle formation needs a whole '
                         f'number of wavelengths (the ring closes on itself)')
    zmax = float((p or {}).get('flight', {}).get('max_accel_z_mps2', DEFAULT_MAX_ACCEL_Z))
    a_budget = min(pcfg.accel_max, WAVE_Z_ACCEL_SHARE * zmax)
    A, w = pcfg.wave_amplitude, 2 * math.pi / pcfg.wave_period_s
    if A * w > pcfg.velocity_max:
        raise ValueError(f'wave too fast: amplitude {A:g} m / period {pcfg.wave_period_s:g} s needs {A * w:.3f} m/s '
                         f'vertically > flight.max_speed_mps {pcfg.velocity_max:g}. Lower wave.amplitude_m or raise '
                         f'wave.period_s')
    if A * w * w > a_budget:
        raise ValueError(f'wave too sharp: amplitude {A:g} m / period {pcfg.wave_period_s:g} s needs '
                         f'{A * w * w:.3f} m/s^2 vertically > {a_budget:.3f} ({WAVE_Z_ACCEL_SHARE:.0%} of '
                         f'flight.max_accel_z_mps2 {zmax:g}, the rest is feedback headroom). Lower wave.amplitude_m '
                         f'or raise wave.period_s (needs period >= '
                         f'{2 * math.pi * math.sqrt(A / a_budget):.2f} s at this amplitude)')
    ramp0 = pcfg.wave_ramp_s
    while True:
        v, a = nominal_wave_peaks(pcfg, 'line')  # vertical part; the planner re-checks with the rotation
        if v <= pcfg.velocity_max + 1e-9 and a <= a_budget + 1e-9:
            break
        if pcfg.wave_ramp_s > 6 * pcfg.wave_period_s:
            raise ValueError(f'wave cannot be started within limits even with a {pcfg.wave_ramp_s:.1f} s ramp')
        pcfg.wave_ramp_s = round(pcfg.wave_ramp_s * 1.15 + 0.05, 2)
    if pcfg.wave_ramp_s != ramp0:
        notes.append(f'wave.ramp_s {ramp0:g} s -> {pcfg.wave_ramp_s:g} s so the amplitude ramp-up stays within '
                     f'{a_budget:.3f} m/s^2 vertical (peak now {a:.3f} m/s^2, {v:.3f} m/s)')
    pcfg.check()
    return notes


def summary(p: dict) -> str:
    """One-line description for logs."""
    bases = ''.join(f' <- {Path(b).name}' for b in p.get('_base_paths', []))
    return f"params file: {p.get('_path', '(none, built-in defaults)')}{bases}"
