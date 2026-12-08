"""
Spatio-temporal check: are two drones closer than the buffer *at the same time*?

Method
------
1. Take the time window in which both drones are flying.
2. Split it at every waypoint time of either drone. Inside each piece both
   drones move in straight lines at constant velocity, so their separation is
   ``offset + relative_velocity * s``.
3. For each piece, solve the quadratic ``|separation(s)|² < buffer²`` exactly.
   This gives the entry and exit times with no sampling, so fast drones cannot
   slip through between samples.
4. Join pieces that touch into one conflict interval, and keep the closest
   approach inside it.

Cost is ``O(P + S)`` pieces per pair of flights.

Author: Subhrajit Mahana
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from .geometry import closest_approach, time_within_radius
from .models import Point3
from .trajectory import Trajectory


@dataclass(frozen=True)
class Conflict:
    """A time interval in which another drone is inside the primary's safety buffer."""

    flight_id: str
    t_enter: float              # first moment the separation drops below the buffer
    t_exit: float               # moment it rises back to the buffer
    t_closest: float            # moment of minimum separation
    min_distance: float         # minimum separation during the conflict
    primary_position: Point3    # primary drone position at t_closest
    other_position: Point3      # other drone position at t_closest

    @property
    def duration(self) -> float:
        return self.t_exit - self.t_enter

    def describe(self, safety_buffer: Optional[float] = None) -> str:
        """One-paragraph, human-readable explanation of the conflict."""
        x, y, z = self.primary_position
        ox, oy, oz = self.other_position
        buffer_text = f" (buffer {safety_buffer:g})" if safety_buffer is not None else ""
        return (
            f"Conflict with {self.flight_id} from t={self.t_enter:.2f} to t={self.t_exit:.2f} "
            f"({self.duration:.2f} s). Closest approach {self.min_distance:.2f}{buffer_text} "
            f"at t={self.t_closest:.2f}: primary at ({x:.1f}, {y:.1f}, {z:.1f}), "
            f"{self.flight_id} at ({ox:.1f}, {oy:.1f}, {oz:.1f})."
        )


@dataclass(frozen=True)
class PairAnalysis:
    """Everything the temporal check learned about one (primary, other) pair."""

    flight_id: str
    conflicts: List[Conflict]
    min_separation: Optional[float]     # None if the two time windows never overlap
    t_min_separation: Optional[float]


def _as_point(vector: np.ndarray) -> Point3:
    return (float(vector[0]), float(vector[1]), float(vector[2]))


def analyse_pair(primary: Trajectory, other: Trajectory, safety_buffer: float) -> PairAnalysis:
    """Find all conflict intervals and the minimum separation between two flights."""
    window_start = max(primary.t_start, other.t_start)
    window_end = min(primary.t_end, other.t_end)
    if window_start > window_end:
        return PairAnalysis(other.flight_id, [], None, None)

    # Times where either drone changes direction or speed, inside the shared window.
    # If the windows only touch at one instant, this gives a single zero-length piece.
    breakpoints = np.union1d(primary.times, other.times)
    breakpoints = breakpoints[(breakpoints > window_start) & (breakpoints < window_end)]
    edges = np.concatenate(([window_start], breakpoints, [window_end]))

    pieces: List[Conflict] = []
    best_distance, best_time = np.inf, window_start

    for t0, t1 in zip(edges[:-1], edges[1:]):
        length = float(t1 - t0)
        offset = primary.position_at(t0) - other.position_at(t0)
        if length > 0.0:
            relative_velocity = (primary.position_at(t1) - other.position_at(t1) - offset) / length
        else:
            relative_velocity = np.zeros(3)

        s_closest, distance = closest_approach(offset, relative_velocity, length)
        if distance < best_distance:
            best_distance, best_time = distance, float(t0 + s_closest)

        inside = time_within_radius(offset, relative_velocity, length, safety_buffer)
        if inside is None:
            continue
        t_closest = float(t0 + s_closest)
        pieces.append(Conflict(
            flight_id=other.flight_id,
            t_enter=float(t0 + inside[0]),
            t_exit=float(t0 + inside[1]),
            t_closest=t_closest,
            min_distance=distance,
            primary_position=_as_point(primary.position_at(t_closest)),
            other_position=_as_point(other.position_at(t_closest)),
        ))

    return PairAnalysis(other.flight_id, _merge_touching(pieces), float(best_distance), best_time)


def _merge_touching(pieces: List[Conflict]) -> List[Conflict]:
    """Join conflict pieces that continue across a waypoint time into one interval."""
    merged: List[Conflict] = []
    for piece in pieces:
        if merged:
            last = merged[-1]
            tolerance = 1e-9 * max(1.0, abs(last.t_exit))
            if piece.t_enter <= last.t_exit + tolerance:
                closest = piece if piece.min_distance < last.min_distance else last
                merged[-1] = Conflict(
                    flight_id=last.flight_id,
                    t_enter=last.t_enter,
                    t_exit=max(last.t_exit, piece.t_exit),
                    t_closest=closest.t_closest,
                    min_distance=closest.min_distance,
                    primary_position=closest.primary_position,
                    other_position=closest.other_position,
                )
                continue
        merged.append(piece)
    return merged


def find_conflicts(primary: Trajectory, other: Trajectory, safety_buffer: float) -> List[Conflict]:
    """Conflict intervals between two flights (see module docstring)."""
    return analyse_pair(primary, other, safety_buffer).conflicts
