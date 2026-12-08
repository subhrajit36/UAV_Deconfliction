"""
The deconfliction service: the final authority on whether a mission may fly.

Typical use::

    from uav_deconfliction import DeconflictionSystem, Mission, Waypoint

    service = DeconflictionSystem(safety_buffer=10.0)
    service.register_flights(other_missions)          # the known airspace schedule
    result = service.check_mission(primary_mission)
    print(result.status)                              # Status.CLEAR / CONFLICT / INVALID
    print(result.explain())

Decision rule
-------------
A mission is **in conflict** only if another drone is inside the safety buffer
*at the same time* (temporal check). Paths that cross at different times are
reported as *path proximities*: they are advisories and do not block the mission.

The service **fails closed**: if any input is invalid it returns
``Status.INVALID`` and never ``Status.CLEAR``.

Author: Subhrajit Mahana
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, Iterable, List, Optional

from .models import InvalidMissionError, Mission
from .spatial import PathProximity, boxes_overlap, find_path_proximities
from .temporal import Conflict, PairAnalysis, analyse_pair
from .trajectory import Trajectory


class Status(str, Enum):
    """Outcome of a mission check."""

    CLEAR = "clear"
    CONFLICT = "conflict detected"
    INVALID = "invalid input"

    def __str__(self) -> str:
        return self.value


@dataclass
class DeconflictionResult:
    """Everything the service found when checking one mission."""

    status: Status
    primary_id: str
    safety_buffer: float
    conflicts: List[Conflict] = field(default_factory=list)
    path_proximities: List[PathProximity] = field(default_factory=list)
    separations: Dict[str, PairAnalysis] = field(default_factory=dict)
    errors: List[str] = field(default_factory=list)

    @property
    def is_clear(self) -> bool:
        return self.status is Status.CLEAR

    @property
    def conflicting_flights(self) -> List[str]:
        """IDs of the flights that cause at least one conflict, in first-conflict order."""
        return list(dict.fromkeys(c.flight_id for c in self.conflicts))

    def explain(self) -> str:
        """Multi-line, human-readable report of the check."""
        lines = [f"Mission {self.primary_id}: {self.status.value.upper()} "
                 f"(safety buffer {self.safety_buffer:g})"]

        if self.status is Status.INVALID:
            lines += [f"  - {error}" for error in self.errors]
            return "\n".join(lines)

        for number, conflict in enumerate(self.conflicts, start=1):
            lines.append(f"  [{number}] {conflict.describe()}")

        conflicting = set(self.conflicting_flights)
        advisory_flights = dict.fromkeys(
            p.flight_id for p in self.path_proximities if p.flight_id not in conflicting
        )
        for flight_id in advisory_flights:
            analysis = self.separations.get(flight_id)
            closest = min(p.distance for p in self.path_proximities if p.flight_id == flight_id)
            if analysis is None or analysis.min_separation is None:
                timing = "but the two flights are never airborne at the same time"
            else:
                timing = (f"but never at the same time (closest actual separation "
                          f"{analysis.min_separation:.2f} at t={analysis.t_min_separation:.2f})")
            where = (f"crosses {flight_id}'s route" if closest < 1e-6
                     else f"passes within {closest:.2f} of {flight_id}'s route")
            lines.append(f"  [advisory] Route {where} {timing}.")

        if self.status is Status.CLEAR and not advisory_flights:
            lines.append("  No other flight comes within the safety buffer.")
        return "\n".join(lines)

    def to_dict(self) -> dict:
        """JSON-serialisable form of the result."""
        return {
            "status": self.status.value,
            "primary_id": self.primary_id,
            "safety_buffer": self.safety_buffer,
            "conflicting_flights": self.conflicting_flights,
            "conflicts": [
                {
                    "flight_id": c.flight_id,
                    "t_enter": c.t_enter,
                    "t_exit": c.t_exit,
                    "t_closest": c.t_closest,
                    "min_distance": c.min_distance,
                    "primary_position": list(c.primary_position),
                    "other_position": list(c.other_position),
                }
                for c in self.conflicts
            ],
            "path_proximities": [
                {
                    "flight_id": p.flight_id,
                    "primary_segment": p.primary_segment,
                    "other_segment": p.other_segment,
                    "distance": p.distance,
                    "primary_point": list(p.primary_point),
                    "other_point": list(p.other_point),
                }
                for p in self.path_proximities
            ],
            "errors": list(self.errors),
        }


class DeconflictionSystem:
    """
    Central deconfliction service holding the schedule of the airspace.

    Args:
        safety_buffer: Minimum allowed separation between two drones (same
            unit as the coordinates). Must be a positive, finite number.
        flights: Optional missions to register straight away.
    """

    def __init__(self, safety_buffer: float = 10.0, flights: Optional[Iterable[Mission]] = None):
        if isinstance(safety_buffer, bool) or not isinstance(safety_buffer, (int, float)) \
                or not math.isfinite(safety_buffer) or safety_buffer <= 0:
            raise ValueError(f"safety_buffer must be a positive finite number, got {safety_buffer!r}")
        self.safety_buffer = float(safety_buffer)
        self._flights: Dict[str, Trajectory] = {}
        if flights is not None:
            self.register_flights(flights)

    # --------------------------------------------------------------- schedule
    @property
    def flight_ids(self) -> List[str]:
        """IDs of the registered flights, in registration order."""
        return list(self._flights)

    def register_flight(self, mission: Mission) -> None:
        """
        Add a flight to the airspace schedule.

        Raises:
            InvalidMissionError: if the mission is invalid.
            ValueError: if a flight with the same ID is already registered.
        """
        if mission.flight_id in self._flights:
            raise ValueError(f"flight {mission.flight_id!r} is already registered")
        self._flights[mission.flight_id] = Trajectory.from_mission(mission)

    def register_flights(self, missions: Iterable[Mission]) -> None:
        """Register several flights. Nothing is registered if any of them is invalid."""
        missions = list(missions)
        staged: Dict[str, Trajectory] = {}
        for mission in missions:
            if mission.flight_id in self._flights or mission.flight_id in staged:
                raise ValueError(f"flight {mission.flight_id!r} is already registered")
            staged[mission.flight_id] = Trajectory.from_mission(mission)
        self._flights.update(staged)

    def remove_flight(self, flight_id: str) -> None:
        """Remove a flight from the schedule (e.g. it landed or was cancelled)."""
        self._flights.pop(flight_id, None)

    # ------------------------------------------------------------------ query
    def check_mission(
        self, primary: Mission, other_flights: Optional[Iterable[Mission]] = None
    ) -> DeconflictionResult:
        """
        Check a mission against the airspace.

        Args:
            primary: The mission that wants to fly.
            other_flights: Flights to check against. If omitted, the registered
                schedule is used. A registered flight with the same ID as the
                primary is skipped, so a re-submitted plan is not compared with
                its own old version.

        Returns:
            A :class:`DeconflictionResult`. Its ``status`` is ``CLEAR`` only if
            every input is valid and no conflict exists.
        """
        result = DeconflictionResult(Status.INVALID, str(getattr(primary, "flight_id", "?")),
                                     self.safety_buffer)
        if not isinstance(primary, Mission):
            result.errors.append(f"primary mission must be a Mission, got {type(primary).__name__}")
            return result
        try:
            primary_trajectory = Trajectory.from_mission(primary)
        except InvalidMissionError as error:
            result.errors.append(f"primary mission invalid: {error}")
            return result

        others = self._resolve_others(primary.flight_id, other_flights, result.errors)
        if result.errors:
            return result

        for other in others:
            result.path_proximities.extend(
                find_path_proximities(primary_trajectory, other, self.safety_buffer)
            )
            if not boxes_overlap(primary_trajectory, other, self.safety_buffer):
                continue  # the paths are too far apart for any conflict
            analysis = analyse_pair(primary_trajectory, other, self.safety_buffer)
            result.separations[other.flight_id] = analysis
            result.conflicts.extend(analysis.conflicts)

        result.conflicts.sort(key=lambda c: (c.t_enter, c.flight_id))
        result.status = Status.CONFLICT if result.conflicts else Status.CLEAR
        return result

    def approve_mission(self, primary: Mission) -> DeconflictionResult:
        """Check a mission against the schedule and register it only if it is clear."""
        result = self.check_mission(primary)
        if result.is_clear:
            self.remove_flight(primary.flight_id)   # replace an older plan, if any
            self.register_flight(primary)
        return result

    def _resolve_others(
        self, primary_id: str, other_flights: Optional[Iterable[Mission]], errors: List[str]
    ) -> List[Trajectory]:
        if other_flights is None:
            return [t for fid, t in self._flights.items() if fid != primary_id]

        trajectories: List[Trajectory] = []
        seen = set()
        for mission in other_flights:
            if not isinstance(mission, Mission):
                errors.append(f"other flight must be a Mission, got {type(mission).__name__}")
                continue
            flight_id = mission.flight_id
            if flight_id == primary_id:
                errors.append(f"flight {flight_id!r} has the same ID as the primary mission")
                continue
            if flight_id in seen:
                errors.append(f"flight ID {flight_id!r} is used more than once")
                continue
            seen.add(flight_id)
            try:
                trajectories.append(Trajectory.from_mission(mission))
            except InvalidMissionError as error:
                errors.append(f"flight invalid: {error}")
        return trajectories


def check_mission(
    primary: Mission, other_flights: Iterable[Mission], safety_buffer: float = 10.0
) -> DeconflictionResult:
    """One-call query interface: check ``primary`` against ``other_flights``."""
    return DeconflictionSystem(safety_buffer).check_mission(primary, other_flights)
