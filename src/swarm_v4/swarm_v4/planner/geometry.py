"""Slot geometry and constrained centre / orientation selection.

WHAT THIS FILE DOES:
  Chooses WHERE the swarm should end up: the slot positions of a line or circle formation, which
  drone goes to which slot, and where in the arena the formation is centred / rotated.

HOW IT WORKS:
  1. line_slots / circle_slots generate N evenly spaced slot positions for a given centre, angle
     and spacing (line) or radius (circle) at hover height.
  2. choose_formation tries candidate centres and rotation angles. A candidate is rejected if any
     slot (or the whole circular orbit) leaves the arena / camera-visible region, or if neighbours
     are closer than the planning clearance.
  3. Candidates centred on the ARENA are tried first and used whenever one fits; candidates centred
     on the swarm's current centroid are only a fallback. Within a family the candidate with the
     least total travel (Hungarian assignment cost) wins.
  4. hungarian() solves the one-to-one drone->slot assignment minimising total squared distance.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.optimize import linear_sum_assignment

from .models import Formation, PlannerConfig

# Offsets (metres) tried around each base centre.
CENTRE_OFFSETS_M = [(0, 0), (-0.4, 0), (0.4, 0), (0, -0.4), (0, 0.4), (-0.4, -0.4), (0.4, 0.4)]
# Number of formation rotation angles tried when the caller does not fix one.
ANGLE_CANDIDATES = 12
# How strongly a candidate is pulled towards the arena centre (cost per m^2 of offset).
ARENA_FAMILY_CENTRE_WEIGHT = 50.0
CENTROID_FAMILY_CENTRE_WEIGHT = 0.08
# Small preference for a smaller circle (cost per m^2 of radius).
RADIUS_WEIGHT = 0.04
# A requested spacing / chord must exceed the planning clearance by this much (metres).
MIN_SPACING_ABOVE_CLEARANCE_M = 0.02
# Auto-selected circle radius is this much larger than the minimum for the spacing (metres).
AUTO_RADIUS_PAD_M = 0.03


def hungarian(starts: np.ndarray, slots: np.ndarray) -> tuple[np.ndarray, float]:
    """One-to-one drone->slot assignment minimising total squared travel distance.

    Returns (slot index per drone in input order, total cost)."""
    cost = np.sum((starts[:, None, :] - slots[None, :, :]) ** 2, axis=2)
    rows, cols = linear_sum_assignment(cost)
    mapping = np.empty(len(starts), dtype=int)
    mapping[rows] = cols
    return mapping, float(cost[rows, cols].sum())


def line_slots(center, angle, n, spacing, z):
    """N evenly spaced slots along a straight line through `center` at heading `angle`."""
    offsets = (np.arange(n) - (n - 1) / 2.0) * spacing
    return np.stack([center[0] + offsets * np.cos(angle),
                     center[1] + offsets * np.sin(angle),
                     np.full(n, z)], axis=-1)


def circle_slots(center, angle, n, radius, z):
    """N evenly spaced slots on a circle of given radius around `center`."""
    theta = angle + 2 * np.pi * np.arange(n) / n
    return np.stack([center[0] + radius * np.cos(theta),
                     center[1] + radius * np.sin(theta),
                     np.full(n, z)], axis=-1)


def min_circle_radius(n: int, spacing: float) -> float:
    """Radius whose neighbouring-slot chord equals `spacing`.

    A single drone has no neighbour, so the chord formula (sin(pi/1) = 0) does not apply: it orbits a circle of
    diameter `spacing` instead, which keeps the rotating circle formation meaningful and inside the arena."""
    if n < 2:
        return spacing / 2
    return spacing / (2 * math.sin(math.pi / n))


def _validate_request(n: int, task: str, cfg: PlannerConfig, spacing: float, radius: float | None):
    """Reject a formation request that can never be safe, with a message saying why."""
    min_spacing = cfg.planning_clearance_m + MIN_SPACING_ABOVE_CLEARANCE_M
    if not cfg.n_min <= n <= cfg.n_max:
        raise ValueError(f'n must be {cfg.n_min} to {cfg.n_max}')
    if spacing < min_spacing:
        raise ValueError(f'spacing {spacing:.3f} m must be >= planning clearance + 2 cm ({min_spacing:.3f} m)')
    if radius is not None:
        if task != 'circle':
            raise ValueError('radius only applies to circle')
        chord = 2 * radius * math.sin(math.pi / n) if n > 1 else math.inf     # one drone: no neighbour
        if chord < min_spacing:
            raise ValueError(f'radius {radius:.3f} m too small for N={n}: neighbour chord {chord:.3f} m; '
                             f'need R >= {min_circle_radius(n, min_spacing):.3f} m')
    if task not in ('line', 'circle'):
        raise ValueError('task must be line or circle')


def _circle_inside_box(center, radius, x_min, x_max, y_min, y_max) -> bool:
    """True if the whole circle (the full orbit, not only the sampled slots) lies inside the box."""
    return (x_min <= center[0] - radius and center[0] + radius <= x_max
            and y_min <= center[1] - radius and center[1] + radius <= y_max)


def _formation_misfit(slots, center, radius, task: str, cfg: PlannerConfig) -> str | None:
    """Why the formation does not fit (arena, camera view, neighbour spacing), or None if it fits."""
    margin = cfg.boundary_margin + cfg.slot_margin_m
    bad = [k for k, slot in enumerate(slots) if not cfg.inside(slot, margin)]
    if bad:
        return (f'slot(s) {bad} outside the arena inset by {margin:.2f} m (x {cfg.x_min + margin:+.2f}..'
                f'{cfg.x_max - margin:+.2f}, y {cfg.y_min + margin:+.2f}..{cfg.y_max - margin:+.2f}, z '
                f'{cfg.z_min + margin:.2f}..{cfg.z_max - margin:.2f}); slots ' + _fmt_slots(slots))
    if task == 'circle' and not _circle_inside_box(
            center, radius, cfg.x_min + margin, cfg.x_max - margin,
            cfg.y_min + margin, cfg.y_max - margin):
        return 'circle orbit leaves the inset arena'
    # When calibrated camera limits are available, never plan a wave that will leave the image at its
    # highest altitude. For a rotating circle, check the entire orbit, not only the sampled N slots.
    if cfg.camera_wave_bounds_xy is not None:
        x_min, x_max, y_min, y_max = cfg.camera_wave_bounds_xy
        if task == 'circle':
            if not _circle_inside_box(center, radius, x_min, x_max, y_min, y_max):
                return 'circle orbit leaves the camera view at the wave top'
        elif not all(x_min <= slot[0] <= x_max and y_min <= slot[1] <= y_max for slot in slots):
            return (f'slot(s) outside the camera view at the wave top (x {x_min:+.2f}..{x_max:+.2f}, '
                    f'y {y_min:+.2f}..{y_max:+.2f}); slots ' + _fmt_slots(slots))
    # Pairwise chord or line-slot spacing must be safe independent of Z.
    distances = np.linalg.norm(slots[:, None, :2] - slots[None, :, :2], axis=-1)
    np.fill_diagonal(distances, np.inf)
    if not np.min(distances) >= cfg.planning_clearance_m + 1e-6:
        return f'neighbour spacing {np.min(distances):.3f} m < planning clearance {cfg.planning_clearance_m:.3f} m'
    return None


def _fmt_slots(slots) -> str:
    return '[' + ', '.join(f'({p[0]:+.2f},{p[1]:+.2f})' for p in slots) + ']'


def _formation_fits(slots, center, radius, task: str, cfg: PlannerConfig) -> bool:
    """True if the formation stays in the arena, in camera view, and keeps neighbours apart."""
    return _formation_misfit(slots, center, radius, task, cfg) is None


def _fixed_line(starts: np.ndarray, cfg: PlannerConfig, spacing: float) -> tuple[Formation, np.ndarray]:
    """LINE with a configured pose: angle cfg.line_angle_deg (0 = along world x, the default; 90 = along world y), centre
    cfg.line_center_xy (default (0, 0)). No angle / centre search; the same arena, camera-view and spacing checks as the
    search, and a clear error if the fixed line does not fit. Only the drone->slot assignment is optimised (Hungarian)."""
    angle = math.radians(0.0 if cfg.line_angle_deg is None else float(cfg.line_angle_deg))
    center = np.array([0.0, 0.0] if cfg.line_center_xy is None else [float(v) for v in cfg.line_center_xy])
    slots = line_slots(center, angle, len(starts), spacing, cfg.hover_z)
    why = _formation_misfit(slots, center, 0.0, 'line', cfg)
    if why is not None:
        raise ValueError(f'Fixed line (angle {math.degrees(angle):g} deg, centre ({center[0]:+.2f},{center[1]:+.2f}), '
                         f'{len(starts)} drones at {spacing:.2f} m, hover {cfg.hover_z:.2f} m) does not fit: {why}')
    assignment, travel_cost = hungarian(starts, slots)
    return Formation('line', slots, center, 0.0, float(angle), travel_cost), assignment


def _best_formation_around(base_center, centre_weight: float, arena_center, starts, task: str,
                           cfg: PlannerConfig, angles, radii, spacing: float):
    """Lowest-score fitting formation among the candidates around `base_center`, or None.

    Returns (Formation, drone->slot assignment)."""
    best = None
    for dx, dy in CENTRE_OFFSETS_M:
        center = np.asarray(base_center) + [dx, dy]
        for angle in angles:
            for radius in radii:
                slots = (line_slots(center, float(angle), len(starts), spacing, cfg.hover_z)
                         if task == 'line' else
                         circle_slots(center, float(angle), len(starts), radius, cfg.hover_z))
                if not _formation_fits(slots, center, radius, task, cfg):
                    continue
                assignment, travel_cost = hungarian(starts, slots)
                score = (travel_cost + centre_weight * float(np.sum((center - arena_center) ** 2))
                         + RADIUS_WEIGHT * radius * radius)
                if best is None or score < best[0]:
                    formation = Formation(task, slots, np.array(center), float(radius), float(angle), score)
                    best = (score, formation, assignment)
    return None if best is None else (best[1], best[2])


def choose_formation(starts: np.ndarray, task: str, cfg: PlannerConfig,
                     preferred_angle: float | None = None, radius: float | None = None,
                     spacing: float | None = None) -> tuple[Formation, np.ndarray]:
    """Pick the formation pose and the drone->slot assignment.

    `radius` (circle) and `spacing` (line, or circle minimum chord) are optional
    user overrides; defaults are cfg.nominal_spacing and the auto-selected radius."""
    n = len(starts)
    spacing = cfg.nominal_spacing if spacing is None else float(spacing)
    _validate_request(n, task, cfg, spacing, radius)

    if task == 'line' and (cfg.line_angle_deg is not None or cfg.line_center_xy is not None):
        return _fixed_line(starts, cfg, spacing)

    centroid = np.mean(starts[:, :2], axis=0)
    arena_center = np.array([(cfg.x_min + cfg.x_max) / 2, (cfg.y_min + cfg.y_max) / 2])
    if task == 'circle' and cfg.circle_center_xy is not None:
        arena_center = np.array([float(v) for v in cfg.circle_center_xy])     # preferred centre instead of the arena's
    if preferred_angle is not None:
        angles = np.array([preferred_angle])
    else:
        # A line repeats after half a turn, a circle of n slots after one slot pitch.
        angles = np.linspace(0, math.pi if task == 'line' else 2 * math.pi / n,
                             ANGLE_CANDIDATES, endpoint=False)
    if task == 'line':
        radii = [0.0]
    elif radius is not None:
        radii = [float(radius)]
    else:
        # Deterministic: the radius depends only on N (and spacing), and grows with N.
        radii = [max(min_circle_radius(n, spacing) + AUTO_RADIUS_PAD_M, float(cfg.min_circle_radius_m))]

    # The travel cost (a sum of squared metres) used to dwarf the old 0.08-weighted centring term, so
    # the formation drifted to wherever the drones happened to be instead of the arena centre.
    # Arena-centred candidates are therefore tried first and used whenever any of them fits; the
    # centroid family is only a fallback (e.g. camera_wave_bounds_xy cuts off the centre).
    for base_center, centre_weight in ((arena_center, ARENA_FAMILY_CENTRE_WEIGHT),
                                       (centroid, CENTROID_FAMILY_CENTRE_WEIGHT)):
        found = _best_formation_around(base_center, centre_weight, arena_center, starts, task, cfg,
                                       angles, radii, spacing)
        if found is not None:
            return found
    raise ValueError('No safe line/circle geometry fits the configured arena'
                     + (f' (requested radius {radius:.3f} m)' if radius is not None else ''))
