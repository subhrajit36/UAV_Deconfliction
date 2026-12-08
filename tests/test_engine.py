"""Tests for the deconfliction service and its query interface."""

import json
import math

import pytest

from helpers import make_mission
from uav_deconfliction import (
    DeconflictionSystem,
    InvalidMissionError,
    Mission,
    Status,
    check_mission,
)

PRIMARY = make_mission([(0, 0, 50), (100, 0, 50)], 0, 10)


def head_on(flight_id="HEAD-ON"):
    return make_mission([(100, 0, 50), (0, 0, 50)], 0, 10, flight_id)


def far_away(flight_id="FAR"):
    return make_mission([(0, 500, 50), (100, 500, 50)], 0, 10, flight_id)


@pytest.mark.parametrize("buffer", [0, -1, math.nan, math.inf, True, "5", None])
def test_invalid_safety_buffer_is_rejected(buffer):
    with pytest.raises(ValueError):
        DeconflictionSystem(buffer)


def test_clear_mission():
    result = check_mission(PRIMARY, [far_away()], safety_buffer=10)
    assert result.status is Status.CLEAR
    assert result.is_clear
    assert result.conflicts == []
    assert "No other flight" in result.explain()


def test_conflicting_mission_is_explained():
    result = check_mission(PRIMARY, [far_away(), head_on()], safety_buffer=10)
    assert result.status is Status.CONFLICT
    assert result.conflicting_flights == ["HEAD-ON"]
    text = result.explain()
    assert "CONFLICT DETECTED" in text
    assert "HEAD-ON" in text and "t=4.50" in text and "t=5.50" in text


def test_route_crossing_at_another_time_is_only_an_advisory():
    crossing_later = make_mission([(50, 50, 50), (50, -50, 50)], 5, 15, "LATER")  # at (50,0) at t=10
    result = check_mission(PRIMARY, [crossing_later], safety_buffer=10)
    assert result.status is Status.CLEAR
    assert result.path_proximities and result.path_proximities[0].flight_id == "LATER"
    assert "never at the same time" in result.explain()


def test_no_other_flights_is_clear():
    assert check_mission(PRIMARY, []).status is Status.CLEAR


def test_single_waypoint_primary_hover_is_supported():
    # The original implementation crashed with ZeroDivisionError here.
    hover = make_mission([(50, 0, 50)], 0, 10, "HOVER")
    result = check_mission(hover, [head_on()], safety_buffer=10)
    assert result.status is Status.CONFLICT


def test_invalid_primary_fails_closed():
    result = check_mission(make_mission([(0, 0), (1, 1)], 10, 0), [far_away()])
    assert result.status is Status.INVALID
    assert not result.is_clear
    assert "primary mission invalid" in result.errors[0]
    assert "INVALID INPUT" in result.explain()


def test_primary_that_is_not_a_mission():
    result = check_mission("not a mission", [])
    assert result.status is Status.INVALID


def test_invalid_other_flight_fails_closed():
    broken = make_mission([], 0, 10, "BROKEN")
    result = check_mission(PRIMARY, [far_away(), broken])
    assert result.status is Status.INVALID
    assert any("BROKEN" in e for e in result.errors)


def test_other_flight_that_is_not_a_mission():
    assert check_mission(PRIMARY, [far_away(), 42]).status is Status.INVALID


def test_duplicate_flight_ids_are_rejected():
    result = check_mission(PRIMARY, [far_away("DUP"), head_on("DUP")])
    assert result.status is Status.INVALID
    assert any("more than once" in e for e in result.errors)


def test_other_flight_with_primary_id_is_rejected():
    result = check_mission(PRIMARY, [head_on("PRIMARY")])
    assert result.status is Status.INVALID


def test_conflicts_are_sorted_by_time():
    late = make_mission([(100, 0, 50), (0, 0, 50)], 4, 14, "LATE")
    early = make_mission([(100, 0, 50), (0, 0, 50)], -4, 6, "EARLY")
    result = check_mission(PRIMARY, [late, early], safety_buffer=10)
    times = [c.t_enter for c in result.conflicts]
    assert times == sorted(times)
    assert result.conflicting_flights == ["EARLY", "LATE"]


def test_result_serialises_to_json():
    result = check_mission(PRIMARY, [head_on()], safety_buffer=10)
    data = json.loads(json.dumps(result.to_dict()))
    assert data["status"] == "conflict detected"
    assert data["conflicts"][0]["flight_id"] == "HEAD-ON"
    assert data["conflicts"][0]["t_enter"] == pytest.approx(4.5)


class TestRegisteredSchedule:
    def test_check_against_registered_flights(self):
        service = DeconflictionSystem(10, flights=[far_away(), head_on()])
        assert service.flight_ids == ["FAR", "HEAD-ON"]
        assert service.check_mission(PRIMARY).status is Status.CONFLICT

    def test_registered_flight_with_primary_id_is_skipped(self):
        service = DeconflictionSystem(10, flights=[make_mission([(0, 0, 50), (100, 0, 50)], 0, 10)])
        assert service.check_mission(PRIMARY).status is Status.CLEAR

    def test_duplicate_registration_raises(self):
        service = DeconflictionSystem(10, flights=[far_away()])
        with pytest.raises(ValueError):
            service.register_flight(far_away())

    def test_invalid_registration_raises(self):
        with pytest.raises(InvalidMissionError):
            DeconflictionSystem(10).register_flight(make_mission([], 0, 10, "BAD"))

    def test_batch_registration_is_all_or_nothing(self):
        service = DeconflictionSystem(10)
        with pytest.raises(InvalidMissionError):
            service.register_flights([far_away(), make_mission([], 0, 10, "BAD")])
        assert service.flight_ids == []

    def test_remove_flight(self):
        service = DeconflictionSystem(10, flights=[head_on()])
        service.remove_flight("HEAD-ON")
        assert service.check_mission(PRIMARY).status is Status.CLEAR

    def test_approve_mission_registers_only_clear_missions(self):
        service = DeconflictionSystem(10, flights=[far_away()])
        assert service.approve_mission(PRIMARY).status is Status.CLEAR
        assert "PRIMARY" in service.flight_ids

        # A second drone wanting the same corridor at the same time is now refused.
        copycat = make_mission([(0, 1, 50), (100, 1, 50)], 0, 10, "COPYCAT")
        result = service.approve_mission(copycat)
        assert result.status is Status.CONFLICT
        assert result.conflicting_flights == ["PRIMARY"]
        assert "COPYCAT" not in service.flight_ids


def test_status_string_values():
    assert str(Status.CLEAR) == "clear"
    assert Status.CONFLICT.value == "conflict detected"
    assert isinstance(Mission([], 0, 1).validation_errors(), list)
