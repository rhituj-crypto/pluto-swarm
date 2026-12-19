"""Single source of truth for how many drones the v4 stack supports, and helpers that stay correct for tiny swarms.

The original task is 4..10 drones. The stack now accepts 1..10 so that a single drone (or two or three) can
be flown and watched; every limit check in the code base goes through this module instead of hard-coding "4..10".

  MIN_DRONES, MAX_DRONES      supported range (1..10)
  COMPETITION_MIN_DRONES      the original task minimum (4); only used to decide when the swarm must land
  check_drone_count(n)        validate and return n
  min_flying_drones(n)        how many drones must still be flying for the swarm to continue (min(4, n))
  min_pairwise_distance(P)    smallest distance between any two points, None when there is no pair (n < 2)
"""
from __future__ import annotations

import math

import numpy as np

MIN_DRONES = 1
MAX_DRONES = 10
COMPETITION_MIN_DRONES = 4


def check_drone_count(n, what: str = 'drones') -> int:
    """Return int(n) if MIN_DRONES <= n <= MAX_DRONES, else raise ValueError with the supported range."""
    try:
        k = int(n)
    except (TypeError, ValueError):
        raise ValueError(f'{what}: expected an integer number of drones, got {n!r}') from None
    if k != n or not MIN_DRONES <= k <= MAX_DRONES:
        raise ValueError(f'{what}: {n!r} drones is outside the supported range {MIN_DRONES}..{MAX_DRONES}')
    return k


def min_flying_drones(n: int) -> int:
    """Drones that must remain flying for the mission to go on.

    The original rule is "fewer than 4 flying -> land everyone". For a swarm smaller than 4 that rule would land
    the swarm at once, so the requirement is capped at the swarm size: with n < 4 the swarm lands as soon as ANY
    drone is down (the same behaviour as n = 4)."""
    return min(COMPETITION_MIN_DRONES, max(1, int(n)))


def min_pairwise_distance(points, default=None):
    """Smallest Euclidean distance between any two of `points` (rows or sequences), `default` when fewer than two."""
    pts = [np.asarray(p, dtype=float) for p in points]
    best = math.inf
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            best = min(best, float(np.linalg.norm(pts[i] - pts[j])))
    return default if best == math.inf else best
