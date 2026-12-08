"""Tests for waypoints, missions, validation and the timing model."""

import math

import pytest

from helpers import make_mission
from uav_deconfliction import InvalidMissionError, Mission, Waypoint


def test_waypoint_defaults_to_ground_level():
    assert Waypoint(1, 2).to_tuple() == (1.0, 2.0, 0.0)


def test_valid_mission_has_no_errors():
    mission = make_mission([(0, 0, 10), (10, 0, 10)], 0, 10)
    assert mission.validate()
    assert mission.validation_errors() == []


@pytest.mark.parametrize(
    "kwargs, expected_error",
    [
        (dict(waypoints=[]), "at least one waypoint"),
        (dict(t_start=10, t_end=10), "must be earlier"),
        (dict(t_start=20, t_end=10), "must be earlier"),
        (dict(t_end=math.inf), "finite numbers"),
        (dict(t_start=math.nan), "finite numbers"),
        (dict(t_start=True), "finite numbers"),
        (dict(t_start="0"), "finite numbers"),
        (dict(waypoints=[Waypoint(0, 0), Waypoint(math.nan, 0)]), "non-finite coordinate"),
        (dict(waypoints=[Waypoint(0, 0), (1, 1, 1)]), "is not a Waypoint"),
        (dict(flight_id=""), "flight_id"),
        (dict(waypoint_times=[0]), "entries"),
        (dict(waypoint_times=[0, 5, 10]), "entries"),
        (dict(waypoint_times=[10, 0]), "strictly increasing"),
        (dict(waypoint_times=[0, 0]), "strictly increasing"),
        (dict(waypoint_times=[1, 10]), "start at t_start"),
        (dict(waypoint_times=[0, 9]), "end at t_end"),
        (dict(waypoint_times=[0, math.nan]), "finite"),
    ],
)
def test_invalid_missions_are_reported(kwargs, expected_error):
    fields = dict(waypoints=[Waypoint(0, 0), Waypoint(10, 0)], t_start=0, t_end=10, flight_id="X")
    fields.update(kwargs)
    mission = Mission(**fields)
    errors = mission.validation_errors()
    assert not mission.validate()
    assert any(expected_error in error for error in errors), errors


def test_ensure_valid_names_the_flight():
    mission = make_mission([], 0, 10, flight_id="DRN-9")
    with pytest.raises(InvalidMissionError, match="DRN-9"):
        mission.ensure_valid()


def test_constant_speed_schedule_is_proportional_to_distance():
    mission = make_mission([(0, 0), (10, 0), (10, 30)], 0, 40)
    assert mission.schedule() == pytest.approx([0, 10, 40])


def test_explicit_waypoint_times_are_used():
    mission = make_mission([(0, 0), (10, 0), (10, 0)], 0, 30, times=[0, 5, 30])
    assert mission.schedule() == [0, 5, 30]


def test_single_waypoint_schedule():
    assert make_mission([(5, 5, 5)], 0, 10).schedule() == [0]


def test_all_waypoints_identical_spreads_time_evenly():
    mission = make_mission([(1, 1), (1, 1), (1, 1)], 0, 10)
    assert mission.schedule() == pytest.approx([0, 5, 10])


def test_schedule_of_invalid_mission_raises():
    with pytest.raises(InvalidMissionError):
        make_mission([(0, 0), (1, 1)], 10, 0).schedule()


def test_path_length_and_duration():
    mission = make_mission([(0, 0, 0), (3, 4, 0), (3, 4, 12)], 5, 25)
    assert mission.path_length() == pytest.approx(17)
    assert mission.duration == 20
