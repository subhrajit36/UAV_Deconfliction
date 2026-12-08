"""
Data model for missions: waypoints, missions and their validation.

A mission is an ordered list of 3D waypoints that a drone must fly inside one
overall time window ``[t_start, t_end]``. Units are not fixed by the code, but
every bundled scenario uses metres and seconds.

Timing model
------------
* If ``waypoint_times`` is omitted, the drone is assumed to fly the whole route
  at **constant speed**: each segment gets a share of the time window that is
  proportional to its length.
* If ``waypoint_times`` is given, the drone is at waypoint ``i`` exactly at
  ``waypoint_times[i]``. This allows variable speed and hovering (repeat a
  waypoint with a later time).
* A mission with a single waypoint hovers at that point for the whole window.

Author: Subhrajit Mahana
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from numbers import Real
from typing import List, Optional, Sequence, Tuple

Point3 = Tuple[float, float, float]

# Relative tolerance used when comparing waypoint_times with the mission window.
_TIME_TOLERANCE = 1e-9


class InvalidMissionError(ValueError):
    """Raised when a mission is used before it passes validation."""


def _is_finite_number(value: object) -> bool:
    """True for real, finite numbers (``bool`` is rejected on purpose)."""
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


@dataclass(frozen=True)
class Waypoint:
    """A point in space. ``z`` is the altitude and defaults to 0 for 2D use."""

    x: float
    y: float
    z: float = 0.0

    def to_tuple(self) -> Point3:
        """Return the coordinates as an ``(x, y, z)`` tuple of floats."""
        return (float(self.x), float(self.y), float(self.z))

    def is_finite(self) -> bool:
        """True if every coordinate is a real, finite number."""
        return all(_is_finite_number(v) for v in (self.x, self.y, self.z))


@dataclass
class Mission:
    """
    A waypoint mission flown inside one overall time window.

    Attributes:
        waypoints: Ordered route of the drone. At least one waypoint.
        t_start: Time the mission starts.
        t_end: Time by which the mission must be complete (``t_end > t_start``).
        flight_id: Name used in conflict reports. Must be unique among the
            flights checked together.
        waypoint_times: Optional time at each waypoint. When given it must have
            one entry per waypoint, be strictly increasing, start at
            ``t_start`` and end at ``t_end``.
    """

    waypoints: List[Waypoint]
    t_start: float
    t_end: float
    flight_id: str = "PRIMARY"
    waypoint_times: Optional[List[float]] = None

    # ------------------------------------------------------------------ checks
    def validation_errors(self) -> List[str]:
        """Return a list of human-readable problems. Empty means valid."""
        errors: List[str] = []

        if not isinstance(self.flight_id, str) or not self.flight_id.strip():
            errors.append("flight_id must be a non-empty string")

        if not isinstance(self.waypoints, Sequence) or len(self.waypoints) == 0:
            errors.append("mission needs at least one waypoint")
        else:
            for index, waypoint in enumerate(self.waypoints):
                if not isinstance(waypoint, Waypoint):
                    errors.append(f"waypoint {index} is not a Waypoint")
                elif not waypoint.is_finite():
                    errors.append(f"waypoint {index} has a non-finite coordinate")

        times_ok = _is_finite_number(self.t_start) and _is_finite_number(self.t_end)
        if not times_ok:
            errors.append("t_start and t_end must be finite numbers")
        elif self.t_start >= self.t_end:
            errors.append(f"t_start ({self.t_start}) must be earlier than t_end ({self.t_end})")

        if self.waypoint_times is not None:
            errors.extend(self._waypoint_time_errors(times_ok))

        return errors

    def _waypoint_time_errors(self, window_ok: bool) -> List[str]:
        times = self.waypoint_times
        if not isinstance(times, Sequence):
            return ["waypoint_times must be a list of numbers"]
        if isinstance(self.waypoints, Sequence) and len(times) != len(self.waypoints):
            return [f"waypoint_times has {len(times)} entries but there are "
                    f"{len(self.waypoints)} waypoints"]
        if len(times) < 2:
            return ["waypoint_times needs at least two entries"]
        if not all(_is_finite_number(t) for t in times):
            return ["waypoint_times must contain only finite numbers"]

        errors = []
        if any(later <= earlier for earlier, later in zip(times, times[1:])):
            errors.append("waypoint_times must be strictly increasing")
        if window_ok:
            tolerance = _TIME_TOLERANCE * max(1.0, abs(self.t_start), abs(self.t_end))
            if abs(times[0] - self.t_start) > tolerance or abs(times[-1] - self.t_end) > tolerance:
                errors.append("waypoint_times must start at t_start and end at t_end")
        return errors

    def validate(self) -> bool:
        """True if the mission has no validation errors."""
        return not self.validation_errors()

    def ensure_valid(self) -> None:
        """Raise :class:`InvalidMissionError` listing every problem, if any."""
        errors = self.validation_errors()
        if errors:
            raise InvalidMissionError(f"{self.flight_id!r}: " + "; ".join(errors))

    # ---------------------------------------------------------------- geometry
    @property
    def duration(self) -> float:
        """Length of the mission time window."""
        return self.t_end - self.t_start

    def path_length(self) -> float:
        """Total length of the route through all waypoints."""
        points = [wp.to_tuple() for wp in self.waypoints]
        return sum(math.dist(a, b) for a, b in zip(points, points[1:]))

    def schedule(self) -> List[float]:
        """
        Time at which the drone is at each waypoint.

        Uses ``waypoint_times`` if given, otherwise the constant-speed model.
        Zero-length segments under the constant-speed model take zero time.
        """
        self.ensure_valid()
        if self.waypoint_times is not None:
            return [float(t) for t in self.waypoint_times]

        count = len(self.waypoints)
        if count == 1:
            return [float(self.t_start)]

        points = [wp.to_tuple() for wp in self.waypoints]
        lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
        total = sum(lengths)
        if total == 0.0:
            # Every waypoint is the same point: the drone simply hovers there.
            step = self.duration / (count - 1)
            return [self.t_start + i * step for i in range(count)]

        times = [float(self.t_start)]
        travelled = 0.0
        for length in lengths:
            travelled += length
            times.append(self.t_start + self.duration * travelled / total)
        times[-1] = float(self.t_end)  # remove rounding drift on the last waypoint
        return times
