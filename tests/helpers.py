"""Small helpers shared by the test modules."""

from typing import Optional, Sequence

from uav_deconfliction import Mission, Waypoint


def make_mission(
    points: Sequence[Sequence[float]],
    t_start: float,
    t_end: float,
    flight_id: str = "PRIMARY",
    times: Optional[Sequence[float]] = None,
) -> Mission:
    """Build a mission from plain coordinate tuples."""
    return Mission(
        waypoints=[Waypoint(*p) for p in points],
        t_start=t_start,
        t_end=t_end,
        flight_id=flight_id,
        waypoint_times=list(times) if times is not None else None,
    )
