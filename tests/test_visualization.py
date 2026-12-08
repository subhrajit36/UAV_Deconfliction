"""Smoke tests for the figures and animations (they must render without errors)."""

from pathlib import Path

import numpy as np
import pytest

from helpers import make_mission
from uav_deconfliction import DeconflictionSystem, Scenario, load_scenario
from uav_deconfliction.visualization import (
    FLIGHT_COLORS,
    OVERFLOW_COLOR,
    PRIMARY_COLOR,
    animation_times,
    flight_colors,
    render_animation,
    render_scenario_figure,
)

SCENARIO_DIR = Path(__file__).resolve().parent.parent / "scenarios"


def checked(name):
    scenario = load_scenario(SCENARIO_DIR / name)
    result = DeconflictionSystem(scenario.safety_buffer).check_mission(scenario.primary, scenario.flights)
    return scenario, result


@pytest.mark.parametrize("name", ["02_clear_time_separated.json", "05_conflict_busy_airspace.json"])
def test_scenario_figure_is_written(tmp_path, name):
    scenario, result = checked(name)
    path = render_scenario_figure(scenario, result, tmp_path / "figure.png")
    assert path.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"


def test_animation_is_written(tmp_path):
    scenario, result = checked("03_conflict_head_on.json")
    path = render_animation(scenario, result, tmp_path / "movie.gif", frames=6, dpi=40)
    assert path.read_bytes()[:6] in (b"GIF87a", b"GIF89a")


def test_animation_adds_frames_during_conflicts():
    scenario, result = checked("03_conflict_head_on.json")
    times = animation_times(0, 60, result.conflicts, frames=10, slow_motion_frames=8)
    assert np.all(np.diff(times) > 0)
    conflict = result.conflicts[0]
    inside = times[(times >= conflict.t_enter) & (times <= conflict.t_exit)]
    assert len(inside) >= 8          # the 2 s conflict is not skipped by the 6 s frame step


def test_colours_follow_scenario_order_not_rank():
    flights = [make_mission([(0, 0), (1, 0)], 0, 1, f"F{i}") for i in range(7)]
    scenario = Scenario("many", make_mission([(0, 0), (1, 0)], 0, 1), flights)
    colors = flight_colors(scenario)
    assert colors["PRIMARY"] == PRIMARY_COLOR
    assert [colors[f"F{i}"] for i in range(5)] == list(FLIGHT_COLORS)
    assert colors["F5"] == colors["F6"] == OVERFLOW_COLOR
