"""
UAV strategic deconfliction in shared airspace.

Checks whether a drone's planned waypoint mission is safe to fly, given the
flight schedules of other drones, in 3D space and time.

Public API::

    from uav_deconfliction import (
        Waypoint, Mission, DeconflictionSystem, check_mission, Status,
        load_scenario,
    )

Author: Subhrajit Mahana
"""

from .data_loader import Scenario, ScenarioFormatError, load_scenario, load_scenarios, save_scenario
from .engine import DeconflictionResult, DeconflictionSystem, Status, check_mission
from .models import InvalidMissionError, Mission, Waypoint
from .spatial import PathProximity
from .temporal import Conflict
from .trajectory import Trajectory

__version__ = "1.0.0"

__all__ = [
    "Conflict",
    "DeconflictionResult",
    "DeconflictionSystem",
    "InvalidMissionError",
    "Mission",
    "PathProximity",
    "Scenario",
    "ScenarioFormatError",
    "Status",
    "Trajectory",
    "Waypoint",
    "check_mission",
    "load_scenario",
    "load_scenarios",
    "save_scenario",
]
