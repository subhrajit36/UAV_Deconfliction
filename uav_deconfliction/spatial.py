"""
Spatial check: do two flight *paths* come within the safety buffer?

This check ignores time. It answers "do the routes cross or run close to each
other anywhere?". On its own that is not a conflict, because two drones can
use the same airspace at different times. The engine therefore reports these
results as *path proximities* (advisories) and uses the temporal check to
decide the mission status.

Author: Subhrajit Mahana
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List

import numpy as np

from .geometry import closest_points_between_segments
from .models import Point3
from .trajectory import Trajectory


@dataclass(frozen=True)
class PathProximity:
    """A place where the primary route passes within the buffer of another route."""

    flight_id: str
    primary_segment: int      # segment index on the primary route
    other_segment: int        # segment index on the other flight's route
    distance: float           # minimum distance between the two segments
    primary_point: Point3     # closest point on the primary route
    other_point: Point3       # closest point on the other route


def boxes_overlap(first: Trajectory, second: Trajectory, margin: float) -> bool:
    """Quick rejection test: can the two paths come within ``margin`` at all?"""
    low_1, high_1 = first.bounding_box(margin)
    low_2, high_2 = second.bounding_box()
    return bool(np.all(low_1 <= high_2) and np.all(low_2 <= high_1))


def find_path_proximities(
    primary: Trajectory, other: Trajectory, safety_buffer: float
) -> List[PathProximity]:
    """
    Every pair of route segments that come closer than ``safety_buffer``.

    Cost is ``O(P × S)`` segment tests for ``P`` primary and ``S`` other
    segments, after a bounding-box test that rejects far-away flights at once.
    """
    if not boxes_overlap(primary, other, safety_buffer):
        return []

    proximities: List[PathProximity] = []
    for i in range(len(primary.points) - 1):
        for j in range(len(other.points) - 1):
            closest = closest_points_between_segments(
                primary.points[i], primary.points[i + 1], other.points[j], other.points[j + 1]
            )
            if closest.distance < safety_buffer:
                proximities.append(PathProximity(
                    flight_id=other.flight_id,
                    primary_segment=i,
                    other_segment=j,
                    distance=closest.distance,
                    primary_point=tuple(float(v) for v in closest.point_on_first),
                    other_point=tuple(float(v) for v in closest.point_on_second),
                ))
    return proximities
