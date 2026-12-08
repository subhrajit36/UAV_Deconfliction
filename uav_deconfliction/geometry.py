"""
Low-level 3D geometry used by the spatial and temporal checks.

Everything here works on NumPy arrays of shape ``(3,)`` and has no knowledge of
missions or drones, which keeps it easy to test on its own.

Author: Subhrajit Mahana
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

# Squared lengths below this are treated as zero (degenerate segment / no motion).
_EPSILON = 1e-12


@dataclass(frozen=True)
class SegmentClosestPoints:
    """Result of :func:`closest_points_between_segments`."""

    distance: float
    s: float                 # parameter on segment 1, in [0, 1]
    t: float                 # parameter on segment 2, in [0, 1]
    point_on_first: np.ndarray
    point_on_second: np.ndarray


def _clamp01(value: float) -> float:
    return min(1.0, max(0.0, value))


def closest_points_between_segments(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> SegmentClosestPoints:
    """
    Closest points between segment ``p1→q1`` and segment ``p2→q2`` in 3D.

    Solves for both segment parameters together, clamping to the segment ends.
    This is the standard algorithm from C. Ericson, *Real-Time Collision
    Detection* (2005), section 5.1.9. It handles parallel segments and
    segments that are single points.
    """
    p1, q1, p2, q2 = (np.asarray(v, dtype=float) for v in (p1, q1, p2, q2))
    d1 = q1 - p1                      # direction of segment 1
    d2 = q2 - p2                      # direction of segment 2
    r = p1 - p2
    a = float(d1 @ d1)                # squared length of segment 1
    e = float(d2 @ d2)                # squared length of segment 2
    f = float(d2 @ r)

    if a <= _EPSILON and e <= _EPSILON:          # both segments are points
        s = t = 0.0
    elif a <= _EPSILON:                          # segment 1 is a point
        s = 0.0
        t = _clamp01(f / e)
    else:
        c = float(d1 @ r)
        if e <= _EPSILON:                        # segment 2 is a point
            t = 0.0
            s = _clamp01(-c / a)
        else:
            b = float(d1 @ d2)
            denominator = a * e - b * b          # zero when the segments are parallel
            s = _clamp01((b * f - c * e) / denominator) if denominator > _EPSILON * a * e else 0.0
            t = (b * s + f) / e
            # If t falls outside the segment, clamp it and recompute s for that t.
            if t < 0.0:
                t = 0.0
                s = _clamp01(-c / a)
            elif t > 1.0:
                t = 1.0
                s = _clamp01((b - c) / a)

    closest_1 = p1 + d1 * s
    closest_2 = p2 + d2 * t
    return SegmentClosestPoints(
        distance=float(np.linalg.norm(closest_1 - closest_2)),
        s=s, t=t, point_on_first=closest_1, point_on_second=closest_2,
    )


def segment_distance(p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray) -> float:
    """Minimum distance between two 3D segments."""
    return closest_points_between_segments(p1, q1, p2, q2).distance


def closest_approach(
    offset: np.ndarray, relative_velocity: np.ndarray, duration: float
) -> Tuple[float, float]:
    """
    Closest approach of two drones moving in straight lines at constant speed.

    The separation vector is ``offset + relative_velocity * s`` for
    ``s`` in ``[0, duration]``.

    Returns:
        ``(s, distance)``: the time offset of the closest approach and the
        separation at that moment.
    """
    a = float(relative_velocity @ relative_velocity)
    s = 0.0 if a <= _EPSILON else min(duration, max(0.0, -float(offset @ relative_velocity) / a))
    return s, float(np.linalg.norm(offset + relative_velocity * s))


def time_within_radius(
    offset: np.ndarray, relative_velocity: np.ndarray, duration: float, radius: float
) -> Optional[Tuple[float, float]]:
    """
    Time interval during which two linearly moving drones are closer than ``radius``.

    Solves ``|offset + relative_velocity * s|² < radius²`` for ``s`` in
    ``[0, duration]``. Distances exactly equal to ``radius`` do **not** count
    as inside.

    Returns:
        ``(s_enter, s_exit)`` clipped to ``[0, duration]``, or ``None`` if the
        drones never come closer than ``radius`` in that span.
    """
    a = float(relative_velocity @ relative_velocity)
    b = 2.0 * float(offset @ relative_velocity)
    c = float(offset @ offset) - radius * radius

    # If the separation barely changes over the interval (including a
    # zero-length interval), treat it as constant.
    if a * duration * duration <= _EPSILON * max(radius * radius, 1.0):
        return (0.0, duration) if c < 0.0 else None

    discriminant = b * b - 4.0 * a * c
    if discriminant <= 0.0:          # never inside, or only touching the boundary
        return None

    # Numerically stable quadratic roots (avoids cancellation when b ≈ ±root).
    # |q| >= sqrt(discriminant) / 2 > 0, so the divisions are safe.
    q = -0.5 * (b + math.copysign(math.sqrt(discriminant), b))
    first_root, second_root = sorted((q / a, c / q))
    enter, leave = max(0.0, first_root), min(duration, second_root)
    return (enter, leave) if leave > enter else None
