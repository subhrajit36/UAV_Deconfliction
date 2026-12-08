"""Tests for the time-parametrised trajectory."""

import numpy as np
import pytest

from helpers import make_mission
from uav_deconfliction import InvalidMissionError, Trajectory


def test_positions_at_waypoints_and_between():
    trajectory = Trajectory.from_mission(make_mission([(0, 0, 0), (10, 0, 0), (10, 10, 20)], 0, 10))
    # Length 10 then sqrt(500) ≈ 22.36, so the corner is reached at t ≈ 3.09.
    corner_time = 10 * 10 / (10 + np.sqrt(500))
    np.testing.assert_allclose(trajectory.position_at(0), [0, 0, 0])
    np.testing.assert_allclose(trajectory.position_at(corner_time), [10, 0, 0])
    np.testing.assert_allclose(trajectory.position_at(corner_time / 2), [5, 0, 0])
    np.testing.assert_allclose(trajectory.position_at(10), [10, 10, 20])


def test_position_outside_window_is_none():
    trajectory = Trajectory.from_mission(make_mission([(0, 0), (10, 0)], 5, 15))
    assert trajectory.position_at(4.999) is None
    assert trajectory.position_at(15.001) is None


def test_single_waypoint_hovers_for_whole_window():
    trajectory = Trajectory.from_mission(make_mission([(3, 4, 50)], 0, 60))
    for t in (0, 30, 60):
        np.testing.assert_allclose(trajectory.position_at(t), [3, 4, 50])


def test_repeated_waypoint_does_not_break_timing():
    trajectory = Trajectory.from_mission(make_mission([(0, 0), (0, 0), (10, 0)], 0, 10))
    assert np.all(np.diff(trajectory.times) > 0)
    np.testing.assert_allclose(trajectory.position_at(5), [5, 0, 0])


def test_hover_with_explicit_times():
    mission = make_mission([(0, 0), (10, 0), (10, 0), (20, 0)], 0, 30, times=[0, 10, 20, 30])
    trajectory = Trajectory.from_mission(mission)
    np.testing.assert_allclose(trajectory.position_at(15), [10, 0, 0])
    np.testing.assert_allclose(trajectory.position_at(25), [15, 0, 0])


def test_positions_at_marks_outside_window_as_nan():
    trajectory = Trajectory.from_mission(make_mission([(0, 0), (10, 0)], 0, 10))
    positions = trajectory.positions_at([-1, 5, 11])
    assert np.isnan(positions[0]).all()
    np.testing.assert_allclose(positions[1], [5, 0, 0])
    assert np.isnan(positions[2]).all()


def test_segment_index_at():
    trajectory = Trajectory.from_mission(make_mission([(0, 0), (10, 0), (20, 0)], 0, 20))
    assert trajectory.segment_index_at(0) == 0
    assert trajectory.segment_index_at(9.9) == 0
    assert trajectory.segment_index_at(10.1) == 1
    assert trajectory.segment_index_at(20) == 1


def test_from_invalid_mission_raises():
    with pytest.raises(InvalidMissionError):
        Trajectory.from_mission(make_mission([(0, 0), (1, 0)], 5, 5))


@pytest.mark.parametrize(
    "times, points",
    [
        ([0], [[0, 0, 0]]),                          # too few breakpoints
        ([0, 1], [[0, 0, 0]]),                       # shape mismatch
        ([1, 0], [[0, 0, 0], [1, 0, 0]]),            # times not increasing
    ],
)
def test_constructor_rejects_bad_arrays(times, points):
    with pytest.raises(ValueError):
        Trajectory("X", times, points)
