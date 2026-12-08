"""
Time-parametrised trajectories (3D space + time).

A :class:`Trajectory` is the 4D form of a :class:`~uav_deconfliction.models.Mission`:
a list of ``(time, position)`` breakpoints with straight-line, constant-velocity
motion between them. Both the engine and the plots work on trajectories, so
the timing model in ``models.py`` is applied in exactly one place.

Author: Subhrajit Mahana
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

from .models import Mission


class Trajectory:
    """
    Piecewise-linear trajectory with strictly increasing breakpoint times.

    Attributes:
        flight_id: Name of the flight this trajectory belongs to.
        times: Array of shape ``(k,)``, strictly increasing, ``k >= 2``.
        points: Array of shape ``(k, 3)``; ``points[i]`` is the position at ``times[i]``.
    """

    def __init__(self, flight_id: str, times: np.ndarray, points: np.ndarray):
        times = np.asarray(times, dtype=float)
        points = np.asarray(points, dtype=float)
        if times.ndim != 1 or len(times) < 2:
            raise ValueError("a trajectory needs at least two breakpoint times")
        if points.shape != (len(times), 3):
            raise ValueError(f"points must have shape ({len(times)}, 3), got {points.shape}")
        if np.any(np.diff(times) <= 0):
            raise ValueError("trajectory times must be strictly increasing")
        self.flight_id = flight_id
        self.times = times
        self.points = points

    @classmethod
    def from_mission(cls, mission: Mission) -> "Trajectory":
        """Build the trajectory for a mission (validates the mission first)."""
        times = mission.schedule()            # raises InvalidMissionError if invalid
        points = [wp.to_tuple() for wp in mission.waypoints]

        if len(points) == 1:                  # single waypoint: hover for the whole window
            return cls(mission.flight_id, [mission.t_start, mission.t_end], [points[0], points[0]])

        # The constant-speed model gives zero-length segments zero duration, so
        # repeated breakpoint times can occur. They describe the same point, so
        # keep only one of them.
        kept_times, kept_points = [times[0]], [points[0]]
        for t, p in zip(times[1:], points[1:]):
            if t > kept_times[-1]:
                kept_times.append(t)
                kept_points.append(p)
            else:
                kept_points[-1] = p
        return cls(mission.flight_id, kept_times, kept_points)

    # ----------------------------------------------------------------- queries
    @property
    def t_start(self) -> float:
        return float(self.times[0])

    @property
    def t_end(self) -> float:
        return float(self.times[-1])

    def is_active(self, t: float) -> bool:
        """True if the drone is flying its mission at time ``t``."""
        return self.t_start <= t <= self.t_end

    def position_at(self, t: float) -> Optional[np.ndarray]:
        """Position at time ``t``, or ``None`` outside the mission window."""
        if not self.is_active(t):
            return None
        return np.array([np.interp(t, self.times, self.points[:, axis]) for axis in range(3)])

    def positions_at(self, times: np.ndarray) -> np.ndarray:
        """Positions at many times; rows outside the mission window are ``NaN``."""
        times = np.asarray(times, dtype=float)
        result = np.column_stack(
            [np.interp(times, self.times, self.points[:, axis]) for axis in range(3)]
        )
        result[(times < self.t_start) | (times > self.t_end)] = np.nan
        return result

    def segment_index_at(self, t: float) -> int:
        """Index ``i`` of the segment ``points[i] → points[i + 1]`` active at time ``t``."""
        index = int(np.searchsorted(self.times, t, side="right")) - 1
        return min(max(index, 0), len(self.times) - 2)

    def bounding_box(self, margin: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
        """Axis-aligned box ``(min_corner, max_corner)`` around the path, grown by ``margin``."""
        return self.points.min(axis=0) - margin, self.points.max(axis=0) + margin

    def __repr__(self) -> str:
        return (f"Trajectory({self.flight_id!r}, {len(self.times)} breakpoints, "
                f"t=[{self.t_start:g}, {self.t_end:g}])")
