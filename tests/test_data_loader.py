"""Tests for scenario loading/saving, including the bundled scenarios."""

import json
from pathlib import Path

import pytest

from uav_deconfliction import (
    DeconflictionSystem,
    ScenarioFormatError,
    load_scenario,
    load_scenarios,
    save_scenario,
)
from uav_deconfliction.data_loader import scenario_from_json

SCENARIO_DIR = Path(__file__).resolve().parent.parent / "scenarios"
BUNDLED = sorted(SCENARIO_DIR.glob("*.json"))

MINIMAL = {
    "primary": {"t_start": 0, "t_end": 10, "waypoints": [[0, 0], [10, 0, 5]]},
    "flights": [{"flight_id": "A", "t_start": 0, "t_end": 10,
                 "waypoints": [{"x": 1, "y": 2}, {"x": 3, "y": 4, "z": 5}]}],
}


def write(tmp_path, data, name="scenario.json"):
    path = tmp_path / name
    path.write_text(json.dumps(data) if not isinstance(data, str) else data, encoding="utf-8")
    return path


def test_bundled_scenarios_exist():
    assert len(BUNDLED) >= 5


@pytest.mark.parametrize("path", BUNDLED, ids=lambda p: p.stem)
def test_bundled_scenario_gives_expected_status(path):
    """Regression test: every bundled scenario must keep its documented outcome."""
    scenario = load_scenario(path)
    assert scenario.expected_status is not None
    result = DeconflictionSystem(scenario.safety_buffer).check_mission(scenario.primary, scenario.flights)
    assert result.status.value == scenario.expected_status, result.explain()


def test_waypoint_formats(tmp_path):
    scenario = load_scenario(write(tmp_path, MINIMAL))
    assert scenario.primary.flight_id == "PRIMARY"
    assert [wp.to_tuple() for wp in scenario.primary.waypoints] == [(0, 0, 0), (10, 0, 5)]
    assert [wp.to_tuple() for wp in scenario.flights[0].waypoints] == [(1, 2, 0), (3, 4, 5)]
    assert scenario.safety_buffer == 10.0
    assert scenario.slug == "scenario"


def test_default_flight_ids(tmp_path):
    data = json.loads(json.dumps(MINIMAL))
    del data["flights"][0]["flight_id"]
    assert load_scenario(write(tmp_path, data)).flights[0].flight_id == "FLIGHT-1"


def test_round_trip(tmp_path):
    original = load_scenario(BUNDLED[-1])
    save_scenario(original, tmp_path / "copy.json")
    copy = load_scenario(tmp_path / "copy.json")
    assert copy.primary == original.primary
    assert copy.flights == original.flights
    assert copy.expected_status == original.expected_status


@pytest.mark.parametrize(
    "data, message",
    [
        ([], "top level"),
        ({}, "primary"),
        ({"primary": {"t_start": 0, "t_end": 1}}, "waypoints"),
        ({"primary": {"t_start": 0, "t_end": 1, "waypoints": "nope"}}, "must be a list"),
        ({"primary": {"t_start": 0, "t_end": 1, "waypoints": [[1]]}}, "waypoint must be"),
        ({"primary": {"t_start": 0, "t_end": 1, "waypoints": [{"x": 1}]}}, "missing"),
        ({"primary": {"t_start": 0, "t_end": 1, "waypoints": [[0, 0]],
                      "waypoint_times": 3}}, "waypoint_times"),
        ({"primary": MINIMAL["primary"], "flights": {}}, "'flights' must be a list"),
        ({"primary": MINIMAL["primary"], "flights": [5]}, "must be an object"),
    ],
)
def test_malformed_scenarios_raise_clear_errors(data, message):
    with pytest.raises(ScenarioFormatError, match=message):
        scenario_from_json(data)


def test_invalid_json(tmp_path):
    with pytest.raises(ScenarioFormatError, match="invalid JSON"):
        load_scenario(write(tmp_path, "{not json"))


def test_missing_file(tmp_path):
    with pytest.raises(ScenarioFormatError, match="cannot read"):
        load_scenario(tmp_path / "nope.json")


def test_load_scenarios_needs_a_directory(tmp_path):
    with pytest.raises(ScenarioFormatError, match="not a directory"):
        load_scenarios(tmp_path / "missing")


def test_load_scenarios_sorted(tmp_path):
    write(tmp_path, MINIMAL, "b.json")
    write(tmp_path, MINIMAL, "a.json")
    assert [s.slug for s in load_scenarios(tmp_path)] == ["a", "b"]
