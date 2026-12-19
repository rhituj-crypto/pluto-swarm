"""Controller RC candidate -> Pluto RC channels.

The controller and the supervisor publish candidates as [roll, pitch, yaw, throttle] (1000..2000, 1500 neutral,
throttle = hover value + 75 counts per m/s^2 of vertical acceleration). A Pluto wants roll, pitch, THROTTLE, YAW and,
with altitude hold switched on (AUX3 = 1500, the stock configuration), its throttle stick is NOT thrust:

    firmware (flight/altitudehold.cpp): |throttle - 1500| <= 40  -> hold the current height
                                        otherwise climb rate = (throttle - 1500) / 4 cm/s, limited to -100..+120

throttle.mode = althold_rate (default) maps the candidate's deflection about `center_in` onto that stick: scaled by
`gain`, and pushed over the +-40 dead band (`deadband_comp`) so that a small command is not swallowed.
throttle.mode = direct passes the deflection on around the drone's own measured hover throttle (AUX3 must then
switch altitude hold off).

The gains and signs here are UNCALIBRATED defaults: they have to be confirmed on one drone (props off first).
"""
from __future__ import annotations

import math


class RcMapError(ValueError):
    pass


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def hover_throttle(drone_cfg: dict, v_per_cell: float | None = None) -> float:
    """Direct-mode hover throttle, battery-compensated when hover_ref_v_per_cell is set and a reading exists.

    A Pluto's hover throttle moved ~140 counts between a full and a tired 1S battery (2026-11-19 flights):
    hover = hover_throttle + hover_counts_per_volt * (hover_ref_v_per_cell - v_per_cell), within
    +-hover_comp_max_counts. Without a voltage (or ref None) the plain hover_throttle is used.
    """
    hover = drone_cfg.get('hover_throttle')
    if hover is None:
        raise RcMapError('throttle.mode=direct needs drones.<id>.hover_throttle')
    ref = drone_cfg.get('hover_ref_v_per_cell')
    if ref is None or v_per_cell is None or not math.isfinite(float(v_per_cell)) or not 2.5 < float(v_per_cell) < 4.5:
        return float(hover)
    lim = float(drone_cfg.get('hover_comp_max_counts', 150))
    comp = float(drone_cfg.get('hover_counts_per_volt', 0.0)) * (float(ref) - float(v_per_cell))
    return float(hover) + _clamp(comp, -lim, lim)


def throttle_max(rc_cfg: dict, drone_cfg: dict) -> float:
    """Upper throttle limit of this drone: its own throttle_max, else rc.throttle.max."""
    own = drone_cfg.get('throttle_max')
    return float(rc_cfg['throttle']['max'] if own is None else own)


def map_throttle(value: float, rc_cfg: dict, drone_cfg: dict, v_per_cell: float | None = None) -> int:
    t = rc_cfg['throttle']
    deflection = (float(value) - float(t['center_in'])) * float(t['gain'])
    if t['mode'] == 'althold_rate':
        if abs(deflection) <= float(t['deadband_eps']):
            out = float(t['center_out'])
        else:
            out = float(t['center_out']) + math.copysign(float(t['deadband_comp']) + abs(deflection), deflection)
    else:
        out = hover_throttle(drone_cfg, v_per_cell) + deflection
    return int(round(_clamp(out, float(t['min']), throttle_max(rc_cfg, drone_cfg))))


def map_candidate(candidate, rc_cfg: dict, drone_cfg: dict, v_per_cell: float | None = None) -> tuple[int, int, int, int]:
    """[roll, pitch, yaw, throttle] candidate -> (roll, pitch, throttle, yaw) Pluto stick values.

    Raises RcMapError for anything that is not four finite numbers inside 900..2100 (never guessed or repaired).
    """
    try:
        roll, pitch, yaw, throttle = (float(v) for v in candidate)
    except (TypeError, ValueError) as exc:
        raise RcMapError(f'RC candidate must be 4 numbers: {candidate!r}') from exc
    if not all(math.isfinite(v) and 900.0 <= v <= 2100.0 for v in (roll, pitch, yaw, throttle)):
        raise RcMapError(f'RC candidate out of range: {candidate!r}')
    limit = float(rc_cfg['max_stick_counts'])

    def stick(v, sign, gain, trim=0):
        return int(round(_clamp(1500.0 + _clamp(sign * gain * (v - 1500.0), -limit, limit) + trim, 1000.0, 2000.0)))

    return (stick(roll, rc_cfg['roll_sign'], rc_cfg['roll_gain'], drone_cfg.get('roll_trim', 0)),
            stick(pitch, rc_cfg['pitch_sign'], rc_cfg['pitch_gain'], drone_cfg.get('pitch_trim', 0)),
            map_throttle(throttle, rc_cfg, drone_cfg, v_per_cell),
            stick(yaw, rc_cfg['yaw_sign'], rc_cfg['yaw_gain']))
