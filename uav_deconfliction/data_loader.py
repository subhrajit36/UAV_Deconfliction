"""
Loading and saving scenarios as JSON.

Scenario file format::

    {
      "name": "Head-on conflict",
      "description": "Optional free text.",
      "safety_buffer": 10,
      "expected_status": "conflict detected",          # optional, used by tests
      "primary": {
        "flight_id": "PRIMARY",
        "t_start": 0, "t_end": 60,
        "waypoints": [[0, 0, 50], [300, 0, 50]]        # [x, y] or [x, y, z]
      },
      "flights": [
        {
          "flight_id": "DRN-101",
          "t_start": 0, "t_end": 60,
          "waypoints": [{"x": 300, "y": 2, "z": 52}, {"x": 0, "y": 2, "z": 52}],
          "waypoint_times": [0, 60]                     # optional
        }
      ]
    }

Author: Subhrajit Mahana
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, List, Optional, Union

from .models import Mission, Waypoint

PathLike = Union[str, Path]


class ScenarioFormatError(ValueError):
    """Raised when a scenario file cannot be read or has the wrong structure."""


@dataclass
class Scenario:
    """A primary mission plus the other flights in the airspace."""

    name: str
    primary: Mission
    flights: List[Mission]
    safety_buffer: float = 10.0
    description: str = ""
    expected_status: Optional[str] = None
    source: Optional[Path] = field(default=None, compare=False)

    @property
    def slug(self) -> str:
        """File-name-friendly name, taken from the source file when there is one."""
        if self.source is not None:
            return self.source.stem
        return "".join(ch if ch.isalnum() else "_" for ch in self.name.lower()).strip("_")


# --------------------------------------------------------------------- parsing
def waypoint_from_json(value: Any, where: str) -> Waypoint:
    """Parse ``[x, y]``, ``[x, y, z]`` or ``{"x":…, "y":…, "z":…}`` into a Waypoint."""
    if isinstance(value, dict):
        try:
            return Waypoint(value["x"], value["y"], value.get("z", 0.0))
        except KeyError as missing:
            raise ScenarioFormatError(f"{where}: waypoint is missing {missing}") from None
    if isinstance(value, (list, tuple)) and len(value) in (2, 3):
        return Waypoint(*value)
    raise ScenarioFormatError(f"{where}: waypoint must be [x, y], [x, y, z] or an object, got {value!r}")


def mission_from_json(data: Any, where: str, default_id: str) -> Mission:
    """Parse one mission object. Values are checked later by ``Mission.validate``."""
    if not isinstance(data, dict):
        raise ScenarioFormatError(f"{where}: mission must be an object")
    for key in ("t_start", "t_end", "waypoints"):
        if key not in data:
            raise ScenarioFormatError(f"{where}: missing required key {key!r}")
    if not isinstance(data["waypoints"], list):
        raise ScenarioFormatError(f"{where}: 'waypoints' must be a list")

    times = data.get("waypoint_times")
    if times is not None and not isinstance(times, list):
        raise ScenarioFormatError(f"{where}: 'waypoint_times' must be a list")

    return Mission(
        waypoints=[waypoint_from_json(wp, f"{where}.waypoints[{i}]")
                   for i, wp in enumerate(data["waypoints"])],
        t_start=data["t_start"],
        t_end=data["t_end"],
        flight_id=str(data.get("flight_id", default_id)),
        waypoint_times=times,
    )


def scenario_from_json(data: Any, source: Optional[Path] = None) -> Scenario:
    """Build a :class:`Scenario` from already-parsed JSON data."""
    where = str(source) if source else "scenario"
    if not isinstance(data, dict):
        raise ScenarioFormatError(f"{where}: top level must be an object")
    if "primary" not in data:
        raise ScenarioFormatError(f"{where}: missing required key 'primary'")
    flights = data.get("flights", [])
    if not isinstance(flights, list):
        raise ScenarioFormatError(f"{where}: 'flights' must be a list")

    return Scenario(
        name=str(data.get("name", source.stem if source else "scenario")),
        description=str(data.get("description", "")),
        safety_buffer=data.get("safety_buffer", 10.0),
        expected_status=data.get("expected_status"),
        primary=mission_from_json(data["primary"], f"{where}: primary", "PRIMARY"),
        flights=[mission_from_json(f, f"{where}: flights[{i}]", f"FLIGHT-{i + 1}")
                 for i, f in enumerate(flights)],
        source=source,
    )


def load_scenario(path: PathLike) -> Scenario:
    """Read one scenario JSON file."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except OSError as error:
        raise ScenarioFormatError(f"{path}: cannot read file ({error.strerror})") from error
    except json.JSONDecodeError as error:
        raise ScenarioFormatError(f"{path}: invalid JSON ({error})") from error
    return scenario_from_json(data, path)


def load_scenarios(directory: PathLike) -> List[Scenario]:
    """Read every ``*.json`` scenario in a directory, sorted by file name."""
    directory = Path(directory)
    if not directory.is_dir():
        raise ScenarioFormatError(f"{directory}: not a directory")
    return [load_scenario(path) for path in sorted(directory.glob("*.json"))]


# ------------------------------------------------------------------- writing
def mission_to_json(mission: Mission) -> dict:
    data = {
        "flight_id": mission.flight_id,
        "t_start": mission.t_start,
        "t_end": mission.t_end,
        "waypoints": [list(wp.to_tuple()) for wp in mission.waypoints],
    }
    if mission.waypoint_times is not None:
        data["waypoint_times"] = list(mission.waypoint_times)
    return data


def scenario_to_json(scenario: Scenario) -> dict:
    data = {
        "name": scenario.name,
        "description": scenario.description,
        "safety_buffer": scenario.safety_buffer,
        "primary": mission_to_json(scenario.primary),
        "flights": [mission_to_json(f) for f in scenario.flights],
    }
    if scenario.expected_status is not None:
        data["expected_status"] = scenario.expected_status
    return data


def save_scenario(scenario: Scenario, path: PathLike) -> None:
    """Write a scenario to a JSON file."""
    Path(path).write_text(json.dumps(scenario_to_json(scenario), indent=2) + "\n", encoding="utf-8")
