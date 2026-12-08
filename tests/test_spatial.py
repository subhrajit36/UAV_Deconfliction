"""Tests for the time-independent route proximity check."""

import pytest

from helpers import make_mission
from uav_deconfliction import Trajectory
from uav_deconfliction.spatial import boxes_overlap, find_path_proximities


def trajectory(points, flight_id="X", t_start=0, t_end=10):
    return Trajectory.from_mission(make_mission(points, t_start, t_end, flight_id))


def test_crossing_routes_are_reported():
    primary = trajectory([(0, 0, 10), (100, 0, 10)], "PRIMARY")
    other = trajectory([(50, -50, 10), (50, 50, 10)], "OTHER")
    proximities = find_path_proximities(primary, other, safety_buffer=5)
    assert len(proximities) == 1
    assert proximities[0].flight_id == "OTHER"
    assert proximities[0].distance == pytest.approx(0)
    assert proximities[0].primary_point == pytest.approx((50, 0, 10))


def test_time_is_ignored_by_the_spatial_check():
    primary = trajectory([(0, 0), (100, 0)], "PRIMARY", 0, 10)
    other = trajectory([(50, -50), (50, 50)], "OTHER", 1000, 1010)
    assert len(find_path_proximities(primary, other, safety_buffer=5)) == 1


def test_parallel_routes_outside_buffer():
    primary = trajectory([(0, 0), (100, 0)], "PRIMARY")
    other = trajectory([(0, 12), (100, 12)], "OTHER")
    assert find_path_proximities(primary, other, safety_buffer=10) == []


def test_altitude_separated_routes():
    primary = trajectory([(0, 0, 40), (100, 0, 40)], "PRIMARY")
    other = trajectory([(50, -50, 80), (50, 50, 80)], "OTHER")
    assert find_path_proximities(primary, other, safety_buffer=10) == []


def test_bounding_box_rejection():
    primary = trajectory([(0, 0), (10, 0)], "PRIMARY")
    near = trajectory([(15, 0), (20, 0)], "NEAR")
    far = trajectory([(1000, 0), (1010, 0)], "FAR")
    assert boxes_overlap(primary, near, margin=6)
    assert not boxes_overlap(primary, near, margin=4)
    assert not boxes_overlap(primary, far, margin=10)
