"""Tests for the exact spatio-temporal conflict check."""

import numpy as np
import pytest

from helpers import make_mission
from uav_deconfliction import Trajectory
from uav_deconfliction.temporal import analyse_pair, find_conflicts


def trajectory(points, t_start, t_end, flight_id="X", times=None):
    return Trajectory.from_mission(make_mission(points, t_start, t_end, flight_id, times))


def test_head_on_conflict_interval_is_exact():
    primary = trajectory([(0, 0), (100, 0)], 0, 10, "PRIMARY")
    other = trajectory([(100, 0), (0, 0)], 0, 10, "OTHER")
    # Closing speed 20 m/s, buffer 10 m: |100 - 20t| < 10  <=>  4.5 < t < 5.5
    (conflict,) = find_conflicts(primary, other, safety_buffer=10)
    assert conflict.flight_id == "OTHER"
    assert conflict.t_enter == pytest.approx(4.5)
    assert conflict.t_exit == pytest.approx(5.5)
    assert conflict.t_closest == pytest.approx(5)
    assert conflict.min_distance == pytest.approx(0)
    assert conflict.primary_position == pytest.approx((50, 0, 0))


def test_crossing_at_different_times_is_not_a_conflict():
    primary = trajectory([(0, 0), (100, 0)], 0, 10, "PRIMARY")          # at (50, 0) at t=5
    other = trajectory([(50, 50), (50, -50)], 0, 10, "OTHER")           # reaches (50, 0) at t=5 ...
    assert find_conflicts(primary, other, 10)                           # ... so this one conflicts
    late = trajectory([(50, 50), (50, -50)], 20, 30, "LATE")            # passes 15 s later
    analysis = analyse_pair(primary, late, 10)
    assert analysis.conflicts == []
    assert analysis.min_separation is None                              # never airborne together


def test_fast_drones_between_old_sample_times_are_caught():
    # 200 m/s drones crossing at t = 5.05 s. The old 0.1 s sampling missed this.
    primary = trajectory([(-1010, 0), (990, 0)], 0, 10, "PRIMARY")
    other = trajectory([(0, -1010), (0, 990)], 0, 10, "OTHER")
    (conflict,) = find_conflicts(primary, other, safety_buffer=0.5)
    assert conflict.t_closest == pytest.approx(5.05)
    assert conflict.t_enter < 5.05 < conflict.t_exit
    assert conflict.duration < 0.01


def test_separation_exactly_equal_to_buffer_is_allowed():
    primary = trajectory([(0, 0), (100, 0)], 0, 10, "PRIMARY")
    other = trajectory([(0, 10), (100, 10)], 0, 10, "OTHER")
    analysis = analyse_pair(primary, other, safety_buffer=10)
    assert analysis.conflicts == []
    assert analysis.min_separation == pytest.approx(10)


def test_constant_separation_inside_buffer_is_one_long_conflict():
    primary = trajectory([(0, 0), (100, 0)], 0, 10, "PRIMARY")
    other = trajectory([(0, 9.99), (100, 9.99)], 0, 10, "OTHER")
    (conflict,) = find_conflicts(primary, other, safety_buffer=10)
    assert (conflict.t_enter, conflict.t_exit) == pytest.approx((0, 10))


def test_altitude_separation_prevents_conflict():
    primary = trajectory([(0, 0, 40), (100, 0, 40)], 0, 10, "PRIMARY")
    other = trajectory([(100, 0, 80), (0, 0, 80)], 0, 10, "OTHER")
    analysis = analyse_pair(primary, other, safety_buffer=10)
    assert analysis.conflicts == []
    assert analysis.min_separation == pytest.approx(40)


def test_windows_touching_at_one_instant():
    primary = trajectory([(0, 0), (10, 0)], 0, 10, "PRIMARY")            # lands at (10, 0) at t=10
    other = trajectory([(11, 0), (50, 0)], 10, 20, "OTHER")              # takes off 1 m away at t=10
    (conflict,) = find_conflicts(primary, other, safety_buffer=5)
    assert conflict.t_enter == conflict.t_exit == 10
    assert conflict.min_distance == pytest.approx(1)


def test_conflict_is_merged_across_waypoint_times():
    primary = trajectory([(0, 0), (100, 0)], 0, 10, "PRIMARY")
    escort = trajectory([(x, 1) for x in range(0, 101, 10)], 0, 10, "ESCORT")
    (conflict,) = find_conflicts(primary, escort, safety_buffer=5)
    assert (conflict.t_enter, conflict.t_exit) == pytest.approx((0, 10))


def test_two_separate_encounters_with_the_same_flight():
    primary = trajectory([(0, 0), (100, 0)], 0, 100, "PRIMARY")          # 1 m/s along x
    # Hovers at (20, 0) during t = 15..25, moves over to x = 80 well clear of the
    # primary's line (y = 50), then hovers at (80, 0) during t = 75..85.
    other = trajectory(
        [(20, 50), (20, 0), (20, 0), (20, 50), (80, 50), (80, 0), (80, 0), (80, 50)], 0, 100, "OTHER",
        times=[0, 15, 25, 35, 60, 75, 85, 100],
    )
    conflicts = find_conflicts(primary, other, safety_buffer=3)
    assert len(conflicts) == 2
    assert conflicts[0].t_closest == pytest.approx(20)
    assert conflicts[1].t_closest == pytest.approx(80)


def test_hovering_drone_blocks_its_position():
    primary = trajectory([(0, 0), (100, 0)], 0, 100, "PRIMARY")
    hover = trajectory([(60, 0)], 0, 100, "HOVER")
    (conflict,) = find_conflicts(primary, hover, safety_buffer=5)
    assert (conflict.t_enter, conflict.t_exit) == pytest.approx((55, 65))


def test_random_missions_agree_with_dense_sampling():
    """Property test: the exact intervals must agree with brute-force sampling."""
    rng = np.random.default_rng(seed=42)
    buffer = 15.0
    for _ in range(150):
        def random_trajectory(flight_id):
            count = int(rng.integers(1, 6))
            t_start = float(rng.uniform(0, 50))
            return trajectory([tuple(p) for p in rng.uniform(0, 100, size=(count, 3))],
                              t_start, t_start + float(rng.uniform(5, 100)), flight_id)

        primary, other = random_trajectory("PRIMARY"), random_trajectory("OTHER")
        analysis = analyse_pair(primary, other, buffer)
        start, end = max(primary.t_start, other.t_start), min(primary.t_end, other.t_end)
        if start > end:
            assert analysis.min_separation is None and analysis.conflicts == []
            continue

        times = np.linspace(start, end, 4001)
        distances = np.linalg.norm(primary.positions_at(times) - other.positions_at(times), axis=1)

        def in_conflict(t):
            return any(c.t_enter - 1e-9 <= t <= c.t_exit + 1e-9 for c in analysis.conflicts)

        for t, d in zip(times, distances):
            if d < buffer - 1e-6:
                assert in_conflict(t), f"missed conflict at t={t}, d={d}"
            if d > buffer + 1e-6:
                assert not in_conflict(t), f"false conflict at t={t}, d={d}"

        assert analysis.min_separation <= distances.min() + 1e-9
        for conflict in analysis.conflicts:
            assert conflict.t_enter <= conflict.t_closest <= conflict.t_exit
            assert conflict.min_distance < buffer
