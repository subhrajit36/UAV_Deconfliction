"""Tests for the low-level geometry functions."""

import math

import numpy as np
import pytest

from uav_deconfliction.geometry import (
    closest_approach,
    closest_points_between_segments,
    segment_distance,
    time_within_radius,
)


def v(*coords):
    return np.array(coords, dtype=float)


def brute_force_segment_distance(p1, q1, p2, q2, samples=401):
    s = np.linspace(0, 1, samples)[:, None]
    first = p1 + s * (q1 - p1)
    second = p2 + s * (q2 - p2)
    return np.linalg.norm(first[:, None, :] - second[None, :, :], axis=2).min()


class TestSegmentDistance:
    def test_crossing_segments_touch(self):
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(5, -5, 0), v(5, 5, 0)) == pytest.approx(0)

    def test_oblique_crossing_is_zero(self):
        # The original implementation returned 2.77 here (projected each segment
        # separately instead of solving for both parameters together).
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(2, -5, 0), v(8, 5, 0)) == pytest.approx(0)

    def test_point_near_middle_of_segment(self):
        # The original implementation only compared endpoints here and returned 5.0.
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(5, 0.1, 0), v(5, 0.1, 0)) == pytest.approx(0.1)

    def test_parallel_offset(self):
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(2, 3, 0), v(8, 3, 0)) == pytest.approx(3)

    def test_collinear_overlapping(self):
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(5, 0, 0), v(15, 0, 0)) == pytest.approx(0)

    def test_collinear_with_gap(self):
        assert segment_distance(v(0, 0, 0), v(10, 0, 0), v(12, 0, 0), v(20, 0, 0)) == pytest.approx(2)

    def test_skew_lines_in_3d(self):
        assert segment_distance(v(-1, 0, 0), v(1, 0, 0), v(0, -1, 5), v(0, 1, 5)) == pytest.approx(5)

    def test_both_segments_are_points(self):
        assert segment_distance(v(1, 1, 1), v(1, 1, 1), v(4, 5, 1), v(4, 5, 1)) == pytest.approx(5)

    def test_closest_points_are_clamped_to_segment_ends(self):
        result = closest_points_between_segments(v(0, 0, 0), v(1, 0, 0), v(3, -1, 0), v(3, 1, 0))
        assert result.distance == pytest.approx(2)
        np.testing.assert_allclose(result.point_on_first, [1, 0, 0])
        np.testing.assert_allclose(result.point_on_second, [3, 0, 0])

    def test_random_segments_match_brute_force(self):
        rng = np.random.default_rng(seed=7)
        for _ in range(300):
            p1, q1, p2, q2 = rng.uniform(-5, 5, size=(4, 3))
            result = closest_points_between_segments(p1, q1, p2, q2)
            brute = brute_force_segment_distance(p1, q1, p2, q2)
            # Exact answer can never be larger than any sampled distance...
            assert result.distance <= brute + 1e-9
            # ...and dense sampling gets within a small step of it.
            assert brute - result.distance < 0.1
            # Reported points lie on their segments and give the reported distance.
            assert 0 <= result.s <= 1 and 0 <= result.t <= 1
            assert np.linalg.norm(result.point_on_first - result.point_on_second) == pytest.approx(result.distance)


class TestClosestApproach:
    def test_head_on(self):
        s, distance = closest_approach(v(-10, 0, 0), v(2, 0, 0), duration=10)
        assert s == pytest.approx(5)
        assert distance == pytest.approx(0)

    def test_moving_apart_is_closest_at_start(self):
        s, distance = closest_approach(v(3, 4, 0), v(1, 0, 0), duration=10)
        assert s == 0
        assert distance == pytest.approx(5)

    def test_closest_after_interval_is_clamped_to_end(self):
        s, distance = closest_approach(v(-100, 0, 0), v(1, 0, 0), duration=10)
        assert s == 10
        assert distance == pytest.approx(90)

    def test_no_relative_motion(self):
        s, distance = closest_approach(v(0, 6, 8), v(0, 0, 0), duration=10)
        assert s == 0
        assert distance == pytest.approx(10)


class TestTimeWithinRadius:
    def test_head_on_interval(self):
        # |(-10 + 2s, 1)| < 2  <=>  |2s - 10| < sqrt(3)
        enter, leave = time_within_radius(v(-10, 1, 0), v(2, 0, 0), duration=10, radius=2)
        half_width = math.sqrt(3) / 2
        assert enter == pytest.approx(5 - half_width)
        assert leave == pytest.approx(5 + half_width)

    def test_exactly_touching_the_radius_is_not_inside(self):
        assert time_within_radius(v(-10, 2, 0), v(2, 0, 0), duration=10, radius=2) is None

    def test_never_close(self):
        assert time_within_radius(v(-10, 5, 0), v(2, 0, 0), duration=10, radius=2) is None

    def test_starts_inside(self):
        enter, leave = time_within_radius(v(0, 0, 0), v(1, 0, 0), duration=10, radius=2)
        assert (enter, leave) == pytest.approx((0, 2))

    def test_still_inside_at_end(self):
        enter, leave = time_within_radius(v(-9, 0, 0), v(1, 0, 0), duration=10, radius=2)
        assert (enter, leave) == pytest.approx((7, 10))

    def test_closest_point_outside_interval(self):
        # Would only get close at s = 20, after the interval ends.
        assert time_within_radius(v(-20, 0, 0), v(1, 0, 0), duration=10, radius=2) is None

    def test_constant_separation_inside(self):
        assert time_within_radius(v(1, 0, 0), v(0, 0, 0), duration=10, radius=2) == (0.0, 10)

    def test_constant_separation_outside(self):
        assert time_within_radius(v(3, 0, 0), v(0, 0, 0), duration=10, radius=2) is None

    def test_zero_duration_inside(self):
        assert time_within_radius(v(1, 0, 0), v(5, 0, 0), duration=0, radius=2) == (0.0, 0)

    def test_zero_duration_outside(self):
        assert time_within_radius(v(3, 0, 0), v(5, 0, 0), duration=0, radius=2) is None
