"""hardware.yaml loader: built-in defaults <- YAML file, with strict validation.

Rules (same spirit as swarm_v4/params.py):
  * an unknown section or key is an ERROR (a typo must never be silently ignored);
  * every problem found is reported in ONE exception, not one per run;
  * values that only the test site knows (drone IPs) default to null. `load_hardware_config(require_complete=True)`
    refuses a config that still has them empty, so a hardware run can never start on sim defaults.

File lookup: explicit path -> env SWARM_HARDWARE_CONFIG -> installed share/swarm_v4/config/hardware.yaml ->
the source tree's config/hardware.yaml.
"""
from __future__ import annotations

import copy
import ipaddress
import math
import os
import re

ENV_VAR = 'SWARM_HARDWARE_CONFIG'
# Testing switch: 1/true = run WITHOUT a camera calibration file (nominal lens model, marker-size range for depth),
# exactly as if camera.allow_nominal_intrinsics were true in the file. A calibration file that IS set is still used.
# Set by `hardware_mission.launch.py skip_calibration:=true` or docker compose SKIP_CAMERA_CALIBRATION=true.
SKIP_CALIBRATION_ENV = 'SWARM_SKIP_CAMERA_CALIBRATION'
# Fly a subset of the drones listed in the file:
#   "3"         the first 3 drones (D1, D2, D3)
#   "D1,D2"     these ids; they must be D1..Dk without gaps
#   "m2,m3"     the drones with marker_id 2 and 3, in this order, renumbered D1, D2 for the run (ip, trims, hover data and
#               marker id travel with each drone)
# Empty = every listed drone. The mission requires every SELECTED drone at preflight. Only their IPs must be set.
# Set by `hardware_mission.launch.py drones:=m2,m3`, `hw_preflight --drones m2` or docker compose HARDWARE_DRONES=m2.
# The launch file puts it into the environment of every node, so they all load the same renumbered list.
DRONES_ENV = 'SWARM_HARDWARE_DRONES'
FT_TO_M = 0.3048


def calibration_bypassed() -> bool:
    """True when the environment asks to run without a camera calibration file (see SKIP_CALIBRATION_ENV)."""
    return os.environ.get(SKIP_CALIBRATION_ENV, '').strip().lower() in ('1', 'true', 'yes', 'on')


def selected_drones(value: str | None = None) -> list[str]:
    """Selection from DRONES_ENV (or `value`): "D1, d3" -> ['D1', 'D3'], "3" -> ['D1', 'D2', 'D3'], "m2, M3" -> ['m2', 'm3'];
    [] = no selection (all drones). Marker and drone-id forms cannot be mixed; a repeated marker is an error."""
    raw = os.environ.get(DRONES_ENV, '') if value is None else value
    toks = [t.strip() for t in str(raw).replace(';', ',').split(',') if t.strip()]
    if len(toks) == 1 and toks[0].isdigit():                               # a count
        if not 1 <= int(toks[0]) <= 10:
            raise HardwareConfigError(f'drones {raw!r}: the number of drones must be 1..10')
        return [f'D{k}' for k in range(1, int(toks[0]) + 1)]
    marker = [bool(re.fullmatch(r'[mM]\d+', t)) for t in toks]
    if any(marker):
        if not all(marker):
            raise HardwareConfigError(f'drones {raw!r}: use either marker ids (m2,m3) or drone ids (D1,D2), not both')
        ms = [f'm{int(t[1:])}' for t in toks]
        if len(set(ms)) != len(ms):
            raise HardwareConfigError(f'drones {raw!r}: the same marker is listed twice')
        return ms
    out = []
    for tok in str(raw).replace(';', ',').split(','):
        tok = tok.strip()
        if tok:
            tok = 'D' + tok[1:] if tok[0] in 'dD' else ('D' + tok if tok.isdigit() else tok)   # "1"/"d1" -> "D1"
            if tok not in out:
                out.append(tok)
    return out


def _select_drones(data: dict, source: str) -> dict:
    """Keep only the drones chosen with DRONES_ENV (unchanged when nothing is selected)."""
    sel = selected_drones()
    drones_in = data.get('drones')
    if not sel or not isinstance(drones_in, dict):
        return data
    if sel[0].startswith('m'):
        def marker(d, entry):           # same default as build_config: D1 -> 0, D2 -> 1 ...
            m = (entry or {}).get('marker_id')
            k = _ID_RE.match(str(d))
            return m if m is not None else (int(k.group(1)) - 1 if k else None)
        by_marker = {marker(d, e): e for d, e in drones_in.items()}
        unknown = [s for s in sel if int(s[1:]) not in by_marker]
        if unknown:
            raise HardwareConfigError(f'{DRONES_ENV}={",".join(sel)}: no drone with marker {", ".join(s[1:] for s in unknown)} '
                                      f'in {source} (markers there: {", ".join(str(m) for m in by_marker)})')
        return {**data, 'drones': {f'D{i}': {**(by_marker[int(s[1:])] or {}), 'marker_id': int(s[1:])}
                                   for i, s in enumerate(sel, 1)}}
    listed = {str(d): d for d in drones_in}
    missing = [d for d in sel if d not in listed]
    if missing:
        raise HardwareConfigError(f'{DRONES_ENV}={",".join(sel)}: {", ".join(missing)} not in {source} '
                                  f'(listed drones: {", ".join(listed) or "none"})')
    want = [f'D{k}' for k in range(1, len(sel) + 1)]
    if sorted(sel, key=lambda s: (len(s), s)) != want:
        raise HardwareConfigError(f'{DRONES_ENV}={",".join(sel)}: drone ids must stay consecutive, select '
                                  f'{",".join(want)}. To fly other drones, select them by marker, e.g. m2,m3')
    return {**data, 'drones': {d: drones_in[listed[d]] for d in sel}}

# Per-drone entry (the `drones:` map is keyed by drone id D1..Dn).
DRONE_DEFAULTS = {
    'ip': None,                    # REQUIRED for a hardware run (station-mode address handed out by the router)
    'port': 23,                    # Pluto MSP-over-TCP port
    'marker_id': None,             # ArUco id on top of this drone (default: index, D1 -> 0)
    'marker_yaw_offset_deg': 0.0,  # yaw of the marker's top edge relative to the drone's nose (CCW, from above)
    'roll_trim': 0,                # RC counts added to the roll channel
    'pitch_trim': 0,               # RC counts added to the pitch channel
    'hover_throttle': None,        # throttle.mode=direct only: measured hover throttle of THIS drone
    # direct mode, optional battery compensation: hover = hover_throttle + hover_counts_per_volt * (ref - V/cell),
    # V = the drone's live (smoothed) battery reading; limited to +-hover_comp_max_counts. ref None = off.
    'hover_ref_v_per_cell': None,
    'hover_counts_per_volt': 0.0,
    'hover_comp_max_counts': 150,
    'throttle_max': None,          # upper throttle limit of THIS drone [RC counts]; None = rc.throttle.max
    # 2026-12-05 (tag d3assist): per-drone controller floor assist (mission.yaml takeoff.floor_assist_rc / the code's 0.20 m
    # switch-off height) for THIS drone. None = the global value.
    'floor_assist_rc': None,
    'floor_assist_until_m': None,
    # 2026-12-01 per-drone lift-off boost (direct mode): RC counts added to the throttle from the first flying command
    # after arming, held liftoff_boost_s then faded out over liftoff_boost_fade_s. For a drone that sits on the floor
    # (marker 2: hopped 0.05-0.20 m for 8 s, live_20261201_082239). 0 = off (default for every drone).
    'liftoff_boost_counts': 0,
    'liftoff_boost_s': 3.0,
    'liftoff_boost_fade_s': 3.0,
    # 2026-12-02 per-drone LOW-PACK offset (direct mode): if the drone's RESTING per-cell reading just before arming is
    # below low_pack_below_v, add low_pack_counts + low_pack_counts_per_volt * (low_pack_below_v - V_rest) to the
    # throttle for the WHOLE flight (latched at arming, constant, no fade; reset when disarmed). None = off.
    # For marker 3: on 3.85 V packs its take-off sat 40-70 counts under the hover need (live_20261202_042805).
    'low_pack_below_v': None,
    'low_pack_counts': 0,
    'low_pack_counts_per_volt': 0.0,
    # 2026-12-02 (tag fullpack) FULL-PACK offset, ON for every drone by default: RESTING per-cell reading before arming
    # >= full_pack_above_v -> +full_pack_counts throttle for the whole flight (latched, no fade, reset on disarm). Cancels
    # the -20 take-off offset on full packs (line only ~+15 over the need there; marker 2 hopped 4 s, live_20261202_050045).
    # Set full_pack_counts: 0 on a drone to turn it off.
    'full_pack_above_v': 4.10,
    'full_pack_counts': 0,     # 2026-12-02 (tag liftfix) on request 20 -> 0: replaced by the controller floor assist
                               # (takeoff.floor_assist_rc 20: lift-off only, every pack); +20 all flight biased the hover
}

DEFAULTS = {
    'arena': {
        'size_x_m': 9 * FT_TO_M,   # 9 ft, along world x (image width)
        'size_y_m': 7 * FT_TO_M,   # 7 ft, along world y
        'height_m': 10 * FT_TO_M,  # room height
    },
    'drones': {},
    'link': {
        'rc_hz': 50.0,                 # MSP_SET_RAW_RC stream rate (firmware RX timeout is 0.5 s)
        'attitude_hz': 50.0,
        'altitude_hz': 25.0,
        'status_hz': 5.0,
        'analog_hz': 2.0,
        'connect_timeout_s': 1.0,
        'reconnect_s': 0.5,
        'send_timeout_s': 0.2,
        'link_ok_timeout_s': 0.25,     # no valid reply for this long -> link_ok false
        # 2026-12-01: send-slot schedule (swarm_v4/hardware/link_schedule.py). 'free' = every link on its own timer
        # (default, as before); 'williams' = rounds split into n slots, order rotated by a balanced Latin square.
        'schedule': 'free',
        # 2026-12-04 (tag mvyaml; was HEADING_MAX_AGE_S in hardware_mission.launch.py): the drone heading arrives over
        # Wi-Fi MSP irregularly (stamps up to 130 ms p99); controller / estimator accept a heading this old
        'heading_max_age_s': 0.30,
        # 2026-12-04 (tag cleanup34; were launch argument defaults command_delay_s / max_link_round_trip_s)
        'command_delay_s': 0.06,       # assumed controller -> actuator delay the estimator / planner predict ahead by
        'max_round_trip_s': 0.15,      # slower MSP round trips -> drone not considered synchronised (clock_sync_node)
        # 2026-12-04 (tag backlog): skip a 20 ms frame while the socket still holds more than this many bytes (0 = off)
        'max_backlog_bytes': 0,
    },
    'rc': {
        'aux1': 1500,                  # plutocontrol default
        'aux2': 1000,                  # 1500 = developer mode
        'aux3': 1500,                  # 1500 = altitude hold (throttle is a climb-rate stick)
        'arm_value': 1500,             # AUX4 while armed
        'disarm_value': 1200,          # AUX4 while disarmed
        'idle_throttle': 1000,         # throttle while disarmed / arming (firmware arms only with throttle low)
        'roll_sign': 1.0,              # +1 / -1: flips the controller's roll channel
        'pitch_sign': 1.0,
        'yaw_sign': 1.0,
        'roll_gain': 1.0,              # scale on (candidate - 1500)
        'pitch_gain': 1.0,
        'yaw_gain': 1.0,
        'max_stick_counts': 300,       # hard clamp of roll/pitch/yaw deflection about 1500
        # 2026-12-04 (tag mvyaml; were launch arguments rc_per_rad / rc_per_mps2_thrust)
        'per_rad': 1000.0,             # RC counts per radian of commanded tilt (2026-11-19 fit ~1400; 1000 = cautious)
        'per_mps2_thrust': 75.0,       # UNCALIBRATED: controller throttle counts per m/s^2
        'throttle': {
            'mode': 'althold_rate',    # althold_rate: 1500 = hold height, deflection = climb rate | direct: thrust
            'center_in': 1500.0,       # the controller's hover value (hover_rc_preflight_placeholder)
            'center_out': 1500,        # althold_rate: firmware hold point
            'gain': 1.0,               # output counts per controller count
            'deadband_comp': 40,       # althold_rate: firmware ignores |thr-1500| <= 40; jump over that band
            'deadband_eps': 2.0,       # controller deflection smaller than this is treated as "hold"
            'min': 1100,
            'max': 1900,
            # 2026-12-04 (tag mvyaml; was 60 in hardware_mission.launch.py): direct mode only: the supervisor's own RC
            # (fallback hold / descent) is centred this far BELOW center_in, so a blind descent can only sink
            'fallback_below_hover_counts': 60.0,
        },
    },
    'arming': {
        'arm_hold_s': 0.6,             # throttle low + ARM switch for this long before RC is passed on
        'confirm_timeout_s': 2.0,      # firmware must report ARMED within this, else ARM_REJECTED
        'external_disarm_s': 0.5,      # firmware reports disarmed this long while we fly -> latch disarm
        'idle_disarm_s': 20.0,         # armed on the ground but never commanded -> disarm
        'armed_source': 'status',      # status: MSP_STATUS armed bit | assumed: trust our own command
    },
    'deadman': {
        'hold_after_s': 0.3,           # no fresh RC candidate this long -> level sticks, hold height
        'land_after_s': 1.0,           # still none -> firmware LAND (latched until disarm + re-arm)
        'hold_throttle': 1500,         # throttle used while holding / landing
        'land_timeout_s': 15.0,        # then disarm even if the firmware never reported touchdown
        'use_land_command': True,      # send MSP_SET_COMMAND LAND; false = only the neutral sticks
    },
    'telemetry': {
        'baro_lag_s': 0.05,            # sample age of an MSP_ALTITUDE reply at arrival (MEASURE it)
        'baro_sigma_m': 0.10,          # 1-sigma the estimator fuses the firmware altitude with
        'attitude_lag_s': 0.02,
        'roll_sign': 1.0,
        'pitch_sign': 1.0,
        'cells': 1,                    # battery cells (Pluto: 1S)
        # 2026-12-01 (F1): the Pluto battery reading jumps UP 0.02-0.12 V (median 0.05) within ~3 s of arming; the 3 s
        # smoothing kept the pre-arm (low) value during lift-off -> hover line 5-30 counts too high -> leap. While
        # disarmed the line uses reading + liftoff_v_jump_per_cell; for post_arm_fast_s after arming it uses
        # max(reading, reading at arming + jump) smoothed with post_arm_tau_s. Supervisor battery checks use the raw value.
        'liftoff_v_jump_per_cell': 0.05,
        'post_arm_fast_s': 6.0,
        'post_arm_tau_s': 0.5,
        # 2026-12-05 (tag slowalpha): smoothing of that reading outside the post-arm window, per bridge tick
        # (20 Hz: 0.017 ~ 3 s time constant). Was the constant LineVoltage.SLOW_ALPHA.
        'line_v_slow_alpha': 0.017,
    },
    'heading': {
        'source': 'fused',             # fused: IMU heading + slow marker-yaw offset | marker: marker yaw only
        'imu_sign': -1.0,              # firmware heading is a compass angle (clockwise +); map yaw is CCW +
        'offset_tau_s': 2.0,           # time constant of the IMU->map offset tracking
        'min_fixes': 5,                # marker yaw fixes needed before a heading is published
        'max_marker_age_s': 0.6,       # older marker yaw is not used for the offset
    },
    'shutdown': {
        'action': 'land',              # what the bridge does to armed drones when it stops: land | disarm
    },
    'acc_calibration': {               # accelerometer re-level (MSP_ACC_CALIBRATION) at every bridge start
        'enabled': True,               # live runs only (dry_run never touches the drone's stored settings)
        'max_tilt_deg': 6.0,           # the drone must read less tilt than this before (not standing on something)
        'still_s': 1.0,                # ... and be steady this long (roll/pitch range <= max_wobble_deg)
        'max_wobble_deg': 0.6,
        'run_s': 4.0,                  # firmware: 1000 samples x 3.5 ms + EEPROM write
        'settle_max_s': 8.0,           # afterwards roll/pitch must settle within max_residual_deg of 0 within this
        'max_residual_deg': 1.0,
        'max_attempts': 2,             # a failed check (moved during it) is retried this many times in total
    },
    'camera': {
        'http_host': '0.0.0.0',
        'http_port': 8080,
        'token': '',                   # if set, /frame and /control need ?token=... (page: http://host:8080/?token=...)
        'request_width': 1920,
        'request_height': 1080,
        'request_fps': 30,
        'jpeg_quality': 0.8,
        'device_label': '',            # part of the browser camera name to use, e.g. 'RGB' (empty = automatic choice)
        'calibration_file': None,     # OpenCV / ROS camera_info YAML or JSON with K and distortion
        'allow_nominal_intrinsics': False,
        'nominal_hfov_deg': 70.4,      # Logitech C920 16:9 (78 deg diagonal); only used when allowed above
        'mount_x_m': 0.0,              # lens position in the world frame (origin = centre of the floor)
        'mount_y_m': 0.0,
        'mount_height_m': 9 * FT_TO_M,
        'mount_yaw_deg': 0.0,          # rotation of the image about the optical axis (0: image right = world +x)
        # 2026-12-04 (tag axisturn): fixed turn of the flight frame that tools/show_centres.py adds to the tape alignment
        # (the tape square fixes the axes only modulo 90 deg). 90 = world +y along the long image side.
        'world_axis_turn_deg': 0.0,
        'mount_tilt_deg': [0.0, 0.0],  # small tilt about the camera x / y axes
        'assumed_latency_s': 0.10,     # capture -> arrival when the browser sends no usable capture time
        'max_frame_age_s': 0.5,        # older frames are dropped
        'max_clock_error_s': 0.05,     # browser clock offset uncertainty above this -> use assumed latency
        'floor_tags_enabled': False,   # refine the mount from surveyed floor tags at start-up
        'floor_tag_size_m': 0.15,
        'floor_tags': [],              # [{id: 40, x: 1.0, y: 0.8}, ...]
        # 2026-12-04 (tag mvyaml; were literals in hardware_mission.launch.py)
        'max_age_s_d455': 0.35,        # estimator: oldest camera fix it uses, D455 tracker [s]
        'max_age_s_browser': 0.18,     # ... browser webcam [s]
        'ready_max_age_s': 0.35,       # estimator: flight-ready only with an xy / z fix younger than this [s]
    },
    'marker': {
        'size_m': 0.06,                # black square side
        'dictionary': 'DICT_4X4_50',
        'height_above_com_m': 0.02,
    },
    'perception': {
        'pixel_sigma': 0.5,            # corner localisation noise [px]
        'calib_sigma_xy_m': 0.02,      # camera pose / intrinsics uncertainty at the floor
        'calib_sigma_z_m': 0.03,
        'min_side_px': 10.0,           # smaller markers are rejected
        'max_tilt_deg': 40.0,          # marker normal further from vertical than this -> rejected
        'max_reproj_px': 3.0,
        'z_margin_m': 0.30,            # accepted height range: -margin .. camera height - margin
        'xy_margin_m': 0.50,           # accepted xy range: arena + margin
        'overlay_every': 3,            # live-view overlay every N frames
        'overlay_width': 960,
    },
    'mission': {
        'min_start_sep_m': 0.45,       # preflight: minimum distance between drones on the floor
    },
}

_ID_RE = re.compile(r'^D([1-9][0-9]?)$')


class HardwareConfigError(ValueError):
    """Raised with every problem found in the hardware config."""


def _merge(defaults, given, path, errors):
    out = copy.deepcopy(defaults)
    if given is None:
        return out
    if not isinstance(given, dict):
        errors.append(f'{path}: expected a mapping')
        return out
    for key, value in given.items():
        where = f'{path}.{key}' if path else str(key)
        if key not in defaults:
            errors.append(f'{where}: unknown key (allowed: {", ".join(sorted(defaults))})')
        elif isinstance(defaults[key], dict) and key != 'drones':
            out[key] = _merge(defaults[key], value, where, errors)
        else:
            out[key] = value
    return out


def _num(cfg, path, errors, lo=None, hi=None, integer=False, allow_none=False):
    node = cfg
    for part in path.split('.'):
        node = node[part]
    if node is None and allow_none:
        return
    ok = isinstance(node, (int, float)) and not isinstance(node, bool) and math.isfinite(node)
    if ok and integer and int(node) != node:
        ok = False
    if not ok:
        errors.append(f'{path}: expected {"an integer" if integer else "a number"}, got {node!r}')
        return
    if lo is not None and node < lo or hi is not None and node > hi:
        errors.append(f'{path}: {node!r} outside [{lo}, {hi}]')


def find_config_file(path: str = '') -> str:
    """Resolve the hardware config path ('' = env var, then the packaged default)."""
    candidates = [path, os.environ.get(ENV_VAR, '')]
    for c in candidates:
        if c:
            c = os.path.abspath(os.path.expanduser(c))
            if not os.path.isfile(c):
                raise HardwareConfigError(f'hardware config not found: {c}')
            return c
    try:
        from ament_index_python.packages import get_package_share_directory
        share = os.path.join(get_package_share_directory('swarm_v4'), 'config', 'hardware.yaml')
        if os.path.isfile(share):
            return share
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.normpath(os.path.join(here, '..', '..', 'config', 'hardware.yaml'))
    if os.path.isfile(src):
        return src
    raise HardwareConfigError('no hardware.yaml found: pass hardware_config:=/path or set ' + ENV_VAR)


def validate(cfg: dict, require_complete: bool = False) -> list[str]:
    """Return the list of problems in a merged config (empty = valid)."""
    e: list[str] = []
    for p in ('arena.size_x_m', 'arena.size_y_m', 'arena.height_m'):
        _num(cfg, p, e, 0.5, 50.0)

    drones = cfg['drones']
    if not isinstance(drones, dict) or not drones:
        e.append('drones: list at least one drone (D1, D2, ...)')
        drones = {}
    numbers = []
    for d, entry in drones.items():
        m = _ID_RE.match(str(d))
        if not m:
            e.append(f'drones.{d}: drone ids must be D1, D2, ...')
            continue
        numbers.append(int(m.group(1)))
        ip = entry['ip']
        if ip is None or str(ip).strip() == '':
            if require_complete:
                e.append(f'drones.{d}.ip: not set (the station-mode address of this drone is required)')
        else:
            try:
                ipaddress.ip_address(str(ip))
            except ValueError:
                # host names are allowed; reject only obviously broken values
                if not re.match(r'^[A-Za-z0-9]([A-Za-z0-9.\-]*[A-Za-z0-9])?$', str(ip)):
                    e.append(f'drones.{d}.ip: {ip!r} is not an IP address or host name')
        _num(entry, 'port', e_d := [], 1, 65535, integer=True)
        _num(entry, 'marker_id', e_d, 0, 999, integer=True)
        _num(entry, 'marker_yaw_offset_deg', e_d, -360.0, 360.0)
        _num(entry, 'roll_trim', e_d, -100, 100, integer=True)
        _num(entry, 'pitch_trim', e_d, -100, 100, integer=True)
        _num(entry, 'hover_throttle', e_d, 1100, 1900, allow_none=True)
        _num(entry, 'hover_ref_v_per_cell', e_d, 3.0, 4.4, allow_none=True)
        _num(entry, 'hover_counts_per_volt', e_d, 0.0, 2000.0)
        _num(entry, 'hover_comp_max_counts', e_d, 0, 400, integer=True)
        _num(entry, 'liftoff_boost_counts', e_d, 0, 80, integer=True)
        _num(entry, 'liftoff_boost_s', e_d, 0.0, 10.0)
        _num(entry, 'liftoff_boost_fade_s', e_d, 0.0, 10.0)
        _num(entry, 'low_pack_below_v', e_d, 3.3, 4.2, allow_none=True)
        _num(entry, 'low_pack_counts', e_d, 0, 80, integer=True)
        _num(entry, 'low_pack_counts_per_volt', e_d, 0.0, 400.0)
        _num(entry, 'full_pack_above_v', e_d, 3.9, 4.4, allow_none=True)
        _num(entry, 'full_pack_counts', e_d, 0, 40, integer=True)
        _num(entry, 'floor_assist_rc', e_d, 0.0, 80.0, allow_none=True)          # tag d3assist
        _num(entry, 'floor_assist_until_m', e_d, 0.10, 0.60, allow_none=True)
        if entry.get('throttle_max') is not None:
            _num(entry, 'throttle_max', e_d, 1000, 2000, integer=True)
            lo = cfg['rc']['throttle']['min']
            if not e_d and isinstance(lo, int) and entry['throttle_max'] <= lo:
                e_d.append('throttle_max must be above rc.throttle.min')
        e.extend(f'drones.{d}.{msg}' for msg in e_d)
    if numbers and sorted(numbers) != list(range(1, len(numbers) + 1)):
        e.append(f'drones: ids must be consecutive D1..D{len(numbers)} (got {sorted(drones)})')
    markers = [entry['marker_id'] for entry in drones.values() if isinstance(entry.get('marker_id'), int)]
    if len(set(markers)) != len(markers):
        e.append('drones: marker_id values must be unique')
    endpoints = [(str(entry['ip']), entry['port']) for entry in drones.values() if entry.get('ip')]
    if len(set(endpoints)) != len(endpoints):
        e.append('drones: two drones share the same ip:port')

    for p, lo, hi in (('link.rc_hz', 10, 200), ('link.attitude_hz', 1, 200), ('link.altitude_hz', 1, 200),
                      ('link.status_hz', 0.5, 50), ('link.analog_hz', 0.1, 50), ('link.connect_timeout_s', 0.1, 10),
                      ('link.reconnect_s', 0.05, 10), ('link.send_timeout_s', 0.02, 2),
                      ('link.link_ok_timeout_s', 0.05, 2)):
        _num(cfg, p, e, lo, hi)
    if cfg['link'].get('schedule') not in ('free', 'williams'):
        e.append(f"link.schedule: must be 'free' or 'williams', got {cfg['link'].get('schedule')!r}")
    for p in ('rc.aux1', 'rc.aux2', 'rc.aux3', 'rc.arm_value', 'rc.disarm_value', 'rc.idle_throttle'):
        _num(cfg, p, e, 1000, 2000, integer=True)
    if cfg['rc']['arm_value'] == cfg['rc']['disarm_value']:
        e.append('rc.arm_value and rc.disarm_value must differ')
    for p in ('rc.roll_sign', 'rc.pitch_sign', 'rc.yaw_sign', 'telemetry.roll_sign', 'telemetry.pitch_sign',
              'heading.imu_sign'):
        node = cfg
        for part in p.split('.'):
            node = node[part]
        if node not in (1, -1, 1.0, -1.0):
            e.append(f'{p}: must be +1 or -1')
    for p in ('rc.roll_gain', 'rc.pitch_gain', 'rc.yaw_gain'):
        _num(cfg, p, e, 0.05, 5.0)
    _num(cfg, 'rc.max_stick_counts', e, 20, 500, integer=True)
    _num(cfg, 'camera.world_axis_turn_deg', e, -180.0, 180.0)
    _num(cfg, 'link.max_backlog_bytes', e, 0, 65536, integer=True)
    for p, lo, hi in (('link.heading_max_age_s', 0.05, 2.0), ('link.command_delay_s', 0.0, 0.5),
                      ('link.max_round_trip_s', 0.02, 2.0), ('rc.per_rad', 100.0, 5000.0),
                      ('rc.per_mps2_thrust', 10.0, 300.0), ('rc.throttle.fallback_below_hover_counts', 0.0, 300.0),
                      ('camera.max_age_s_d455', 0.02, 2.0), ('camera.max_age_s_browser', 0.02, 2.0),
                      ('camera.ready_max_age_s', 0.02, 2.0)):
        _num(cfg, p, e, lo, hi)
    thr = cfg['rc']['throttle']
    if thr['mode'] not in ('althold_rate', 'direct'):
        e.append("rc.throttle.mode: must be 'althold_rate' or 'direct'")
    _num(cfg, 'rc.throttle.center_in', e, 1000, 2000)
    _num(cfg, 'rc.throttle.center_out', e, 1000, 2000, integer=True)
    _num(cfg, 'rc.throttle.gain', e, 0.05, 10.0)
    _num(cfg, 'rc.throttle.deadband_comp', e, 0, 100, integer=True)
    _num(cfg, 'rc.throttle.deadband_eps', e, 0.0, 50.0)
    _num(cfg, 'rc.throttle.min', e, 1000, 2000, integer=True)
    _num(cfg, 'rc.throttle.max', e, 1000, 2000, integer=True)
    if isinstance(thr['min'], int) and isinstance(thr['max'], int) and thr['min'] >= thr['max']:
        e.append('rc.throttle.min must be below rc.throttle.max')
    if thr['mode'] == 'direct' and require_complete:
        for d, entry in drones.items():
            if entry.get('hover_throttle') is None:
                e.append(f'drones.{d}.hover_throttle: required when rc.throttle.mode is direct')

    for p, lo, hi in (('arming.arm_hold_s', 0.1, 5), ('arming.confirm_timeout_s', 0.5, 10),
                      ('arming.external_disarm_s', 0.1, 5), ('arming.idle_disarm_s', 1, 600),
                      ('deadman.hold_after_s', 0.05, 2), ('deadman.land_after_s', 0.1, 10),
                      ('deadman.land_timeout_s', 1, 60), ('telemetry.baro_lag_s', 0, 1),
                      ('telemetry.baro_sigma_m', 0.005, 1.9), ('telemetry.attitude_lag_s', 0, 1),
                      ('heading.offset_tau_s', 0.1, 60), ('heading.max_marker_age_s', 0.05, 5)):
        _num(cfg, p, e, lo, hi)
    _num(cfg, 'deadman.hold_throttle', e, 1000, 2000, integer=True)
    _num(cfg, 'telemetry.cells', e, 1, 6, integer=True)
    for p, lo, hi in (('telemetry.liftoff_v_jump_per_cell', 0.0, 0.2), ('telemetry.post_arm_fast_s', 0.0, 30.0),
                      ('telemetry.post_arm_tau_s', 0.05, 5.0), ('telemetry.line_v_slow_alpha', 0.001, 0.5)):
        _num(cfg, p, e, lo, hi)
    _num(cfg, 'heading.min_fixes', e, 1, 200, integer=True)
    if cfg['deadman']['land_after_s'] <= cfg['deadman']['hold_after_s']:
        e.append('deadman.land_after_s must be larger than deadman.hold_after_s')
    if cfg['arming']['armed_source'] not in ('status', 'assumed'):
        e.append("arming.armed_source: must be 'status' or 'assumed'")
    if cfg['heading']['source'] not in ('fused', 'marker'):
        e.append("heading.source: must be 'fused' or 'marker'")
    for p, lo, hi in (('acc_calibration.max_tilt_deg', 0.5, 30), ('acc_calibration.still_s', 0.2, 10),
                      ('acc_calibration.max_wobble_deg', 0.05, 5), ('acc_calibration.run_s', 1, 30),
                      ('acc_calibration.settle_max_s', 0.5, 60), ('acc_calibration.max_residual_deg', 0.1, 10)):
        _num(cfg, p, e, lo, hi)
    _num(cfg, 'acc_calibration.max_attempts', e, 1, 5, integer=True)
    if not isinstance(cfg['acc_calibration']['enabled'], bool):
        e.append('acc_calibration.enabled: must be true or false')
    if cfg['shutdown']['action'] not in ('land', 'disarm'):
        e.append("shutdown.action: must be 'land' or 'disarm'")
    if not isinstance(cfg['deadman']['use_land_command'], bool):
        e.append('deadman.use_land_command: must be true or false')

    cam = cfg['camera']
    _num(cfg, 'camera.http_port', e, 1, 65535, integer=True)
    for p, lo, hi in (('camera.request_width', 160, 7680), ('camera.request_height', 120, 4320),
                      ('camera.request_fps', 1, 120)):
        _num(cfg, p, e, lo, hi, integer=True)
    for p, lo, hi in (('camera.jpeg_quality', 0.1, 1.0), ('camera.nominal_hfov_deg', 10, 170),
                      ('camera.mount_x_m', -20, 20), ('camera.mount_y_m', -20, 20),
                      ('camera.mount_height_m', 0.5, 30), ('camera.mount_yaw_deg', -360, 360),
                      ('camera.assumed_latency_s', 0, 2), ('camera.max_frame_age_s', 0.05, 5),
                      ('camera.max_clock_error_s', 0.001, 1), ('camera.floor_tag_size_m', 0.01, 2)):
        _num(cfg, p, e, lo, hi)
    tilt = cam['mount_tilt_deg']
    if not (isinstance(tilt, (list, tuple)) and len(tilt) == 2
            and all(isinstance(v, (int, float)) and abs(v) <= 30 for v in tilt)):
        e.append('camera.mount_tilt_deg: expected [tilt_x_deg, tilt_y_deg] within +-30')
    for key in ('allow_nominal_intrinsics', 'floor_tags_enabled'):
        if not isinstance(cam[key], bool):
            e.append(f'camera.{key}: must be true or false')
    if not isinstance(cam['token'], str):
        e.append('camera.token: must be a string')
    if cam['device_label'] is None:
        cam['device_label'] = ''
    elif not isinstance(cam['device_label'], str):
        e.append("camera.device_label: must be text, e.g. 'RGB'")
    if cam['calibration_file'] in (None, ''):
        if require_complete and not cam['allow_nominal_intrinsics']:
            e.append('camera.calibration_file: not set (or set camera.allow_nominal_intrinsics: true to fly on '
                     'the nominal lens model)')
    elif not isinstance(cam['calibration_file'], str):
        e.append('camera.calibration_file: expected a path')
    tags = cam['floor_tags']
    if not isinstance(tags, list) or any(
            not (isinstance(t, dict) and set(t) == {'id', 'x', 'y'}
                 and all(isinstance(t[k], (int, float)) for k in ('id', 'x', 'y'))) for t in tags):
        e.append('camera.floor_tags: expected a list of {id, x, y}')
    elif cam['floor_tags_enabled'] is True and not tags:
        e.append('camera.floor_tags_enabled is true but camera.floor_tags is empty')
    elif any(t['id'] in markers for t in tags):
        e.append('camera.floor_tags: a floor tag uses the same id as a drone marker')
    if cam['mount_height_m'] > cfg['arena']['height_m'] + 1e-6:
        e.append('camera.mount_height_m is above arena.height_m')

    _num(cfg, 'marker.size_m', e, 0.01, 1.0)
    _num(cfg, 'marker.height_above_com_m', e, -0.2, 0.2)
    if not (isinstance(cfg['marker']['dictionary'], str) and cfg['marker']['dictionary'].startswith('DICT_')):
        e.append('marker.dictionary: expected an OpenCV name such as DICT_4X4_50')
    for p, lo, hi in (('perception.pixel_sigma', 0.05, 5), ('perception.calib_sigma_xy_m', 0, 0.5),
                      ('perception.calib_sigma_z_m', 0, 0.5), ('perception.min_side_px', 4, 500),
                      ('perception.max_tilt_deg', 5, 89), ('perception.max_reproj_px', 0.2, 50),
                      ('perception.z_margin_m', 0, 2), ('perception.xy_margin_m', 0, 5),
                      ('mission.min_start_sep_m', 0.1, 5)):
        _num(cfg, p, e, lo, hi)
    _num(cfg, 'perception.overlay_every', e, 0, 1000, integer=True)
    _num(cfg, 'perception.overlay_width', e, 160, 3840, integer=True)
    return e


def build_config(data: dict | None, require_complete: bool = False, source: str = '<dict>') -> dict:
    """Merge `data` over the defaults, validate, and return the full config dict."""
    errors: list[str] = []
    cfg = _merge(DEFAULTS, data or {}, '', errors)
    drones_in = (data or {}).get('drones') or {}
    drones = {}
    if not isinstance(drones_in, dict):
        errors.append('drones: expected a mapping of drone id -> settings')
        drones_in = {}
    for d, entry in drones_in.items():
        drones[str(d)] = _merge(DRONE_DEFAULTS, entry, f'drones.{d}', errors)
    for d in sorted(drones, key=lambda s: (len(s), s)):
        if drones[d]['marker_id'] is None:
            m = _ID_RE.match(d)
            drones[d]['marker_id'] = int(m.group(1)) - 1 if m else None
    cfg['drones'] = {d: drones[d] for d in sorted(drones, key=lambda s: (len(s), s))}
    if not errors:
        errors.extend(validate(cfg, require_complete))
    if errors:
        raise HardwareConfigError(f'hardware config {source} has {len(errors)} problem(s):\n  - '
                                  + '\n  - '.join(errors))
    cfg['_path'] = source
    return cfg


def load_hardware_config(path: str = '', require_complete: bool = False) -> dict:
    """Load and validate the hardware config. `require_complete` also rejects unset site values (IPs...)."""
    import yaml
    resolved = find_config_file(path)
    with open(resolved, 'r', encoding='utf-8') as f:
        try:
            data = yaml.safe_load(f) or {}
        except yaml.YAMLError as exc:
            raise HardwareConfigError(f'{resolved}: not valid YAML: {exc}') from exc
    if not isinstance(data, dict):
        raise HardwareConfigError(f'{resolved}: top level must be a mapping')
    data = _select_drones(data, resolved)
    bypass = calibration_bypassed()
    if bypass and isinstance(data.get('camera', {}), dict):
        data = {**data, 'camera': {**(data.get('camera') or {}), 'allow_nominal_intrinsics': True}}
    cfg = build_config(data, require_complete, resolved)
    cfg['_calibration_bypassed'] = bool(bypass and not cfg['camera']['calibration_file'])
    cfg['_drone_selection'] = selected_drones()
    cal = cfg['camera']['calibration_file']
    if cal:                                    # relative calibration paths are relative to the config file
        cal = os.path.expanduser(cal)
        if not os.path.isabs(cal):
            cal = os.path.join(os.path.dirname(resolved), cal)
        cfg['camera']['calibration_file'] = os.path.normpath(cal)
    return cfg


def drone_ids(cfg: dict) -> list[str]:
    return list(cfg['drones'])


def drone_summary(cfg: dict) -> str:
    """'drones: D1=marker 2 (10.0.0.5), D2=marker 3 (10.0.0.7)' for the logs."""
    return 'drones: ' + ', '.join(f'{d}=marker {e["marker_id"]} ({e["ip"] or "no ip"})' for d, e in cfg['drones'].items())


def marker_table(cfg: dict) -> dict[int, str]:
    """ArUco id -> drone id."""
    return {int(entry['marker_id']): d for d, entry in cfg['drones'].items()}


def arena_bounds(cfg: dict) -> tuple[float, float, float, float]:
    """(x_min, x_max, y_min, y_max) with the origin at the centre of the floor."""
    hx, hy = cfg['arena']['size_x_m'] / 2.0, cfg['arena']['size_y_m'] / 2.0
    return -hx, hx, -hy, hy
