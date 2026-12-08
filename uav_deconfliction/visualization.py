"""
Plots and animations of a checked scenario.

* :func:`render_scenario_figure`: one PNG with four panels:
  plan view (x–y), 3D view (x–y–altitude), separation over time, and a
  space–time view (x–y–time).
* :func:`render_animation`: a GIF of all drones moving in 3D over time (the 4D
  view). Conflicts are highlighted while they happen, and the animation slows
  down during them so short conflicts stay visible.

The plots only *draw* what the engine found. Every conflict time and distance
shown comes from :class:`~uav_deconfliction.engine.DeconflictionResult`.

Author: Subhrajit Mahana
"""

from __future__ import annotations

import textwrap
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple, Union

import matplotlib as mpl
import numpy as np
from matplotlib import animation
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Circle

from .data_loader import Scenario
from .engine import DeconflictionResult, Status
from .temporal import Conflict
from .trajectory import Trajectory

# Figures are created with matplotlib.figure.Figure rather than pyplot, so this
# module renders straight to files and never changes the caller's backend.

# ---------------------------------------------------------------- palette
# Categorical colours in a fixed order that was checked for colour-blind
# separation. Colour follows the flight's position in the scenario file, so a
# flight keeps its colour across every plot.
PRIMARY_COLOR = "#257de0"
FLIGHT_COLORS = ("#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17")
OVERFLOW_COLOR = "#9c9c9c"        # 6th and later flights
CONFLICT_COLOR = "#dc3c3d"        # status colour: only used for conflicts
CLEAR_TEXT_COLOR = "#006c10"      # status colour for "clear" text
INK = "#191919"
INK_SECONDARY = "#666666"
GRID_COLOR = "#e7e7e7"
AXIS_COLOR = "#c2c2c2"

STYLE = {
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "axes.edgecolor": AXIS_COLOR,
    "axes.labelcolor": INK_SECONDARY,
    "axes.titlecolor": INK,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.titlelocation": "left",
    "axes.labelsize": 9,
    "axes.grid": True,
    "grid.color": GRID_COLOR,
    "grid.linestyle": "-",
    "grid.linewidth": 0.6,
    "xtick.color": INK_SECONDARY,
    "ytick.color": INK_SECONDARY,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "legend.fontsize": 8,
    "legend.frameon": False,
    "font.family": "sans-serif",
    "text.color": INK,
}

PathLike = Union[str, Path]


def flight_colors(scenario: Scenario) -> Dict[str, str]:
    """Colour for every flight ID, assigned in scenario order (never by rank)."""
    colors = {scenario.primary.flight_id: PRIMARY_COLOR}
    for index, mission in enumerate(scenario.flights):
        colors[mission.flight_id] = FLIGHT_COLORS[index] if index < len(FLIGHT_COLORS) else OVERFLOW_COLOR
    return colors


def _trajectories(scenario: Scenario) -> Tuple[Trajectory, List[Trajectory]]:
    return (Trajectory.from_mission(scenario.primary),
            [Trajectory.from_mission(m) for m in scenario.flights])


def _track(trajectory: Trajectory, t_from: float, t_to: float, samples: int = 60) -> np.ndarray:
    """Positions of a drone between two times (for highlighting a conflict)."""
    return trajectory.positions_at(np.linspace(t_from, t_to, samples))


def _advisories(result: DeconflictionResult):
    """Route crossings with flights that are *not* in conflict (as in ``explain()``)."""
    conflicting = set(result.conflicting_flights)
    return [p for p in result.path_proximities if p.flight_id not in conflicting]


def _set_3d_limits(ax, points: np.ndarray, safety_buffer: float, z_is_time: bool = False) -> None:
    """
    Give x and y the same scale, so a 2 m offset is not stretched to look like
    100 m. Altitude gets at least a few buffers of range so small height
    differences stay readable without being exaggerated.
    """
    low, high = np.nanmin(points, axis=0), np.nanmax(points, axis=0)
    centre = (low + high) / 2
    half_xy = max(high[0] - low[0], high[1] - low[1], 2 * safety_buffer) * 0.55
    ax.set_xlim(centre[0] - half_xy, centre[0] + half_xy)
    ax.set_ylim(centre[1] - half_xy, centre[1] + half_xy)
    if not z_is_time:
        half_z = max(high[2] - low[2], 4 * safety_buffer) * 0.55
        ax.set_zlim(centre[2] - half_z, centre[2] + half_z)
    try:
        ax.set_box_aspect(None, zoom=0.95)
    except TypeError:  # matplotlib < 3.6 has no zoom argument
        pass


def _status_line(result: DeconflictionResult) -> Tuple[str, str]:
    """Status text with an icon, and its colour. Colour is never the only cue."""
    if result.status is Status.CLEAR:
        advisories = len({p.flight_id for p in result.path_proximities})
        extra = f"  ·  {advisories} route-crossing advisory" if advisories else ""
        return f"✔ CLEAR: no drone enters the {result.safety_buffer:g} m buffer{extra}", CLEAR_TEXT_COLOR
    if result.status is Status.CONFLICT:
        count = len(result.conflicts)
        flights = ", ".join(result.conflicting_flights)
        return (f"✖ CONFLICT DETECTED: {count} conflict{'s' if count != 1 else ''} "
                f"with {flights}", CONFLICT_COLOR)
    return "✖ INVALID INPUT", CONFLICT_COLOR


# ------------------------------------------------------------ static panels
def _draw_plan_view(ax, primary, others, colors, result: DeconflictionResult) -> None:
    ax.set_title("Plan view (x–y)")
    for trajectory in others:
        color = colors[trajectory.flight_id]
        ax.plot(trajectory.points[:, 0], trajectory.points[:, 1], "-o", color=color,
                lw=1.8, ms=4, label=trajectory.flight_id, zorder=2)
        ax.annotate(f"{trajectory.flight_id} start", trajectory.points[0, :2], xytext=(4, -11),
                    textcoords="offset points", fontsize=7, color=INK_SECONDARY)
    ax.plot(primary.points[:, 0], primary.points[:, 1], "-o", color=PRIMARY_COLOR,
            lw=2.4, ms=5, label=primary.flight_id, zorder=3)
    ax.annotate(f"{primary.flight_id} start", primary.points[0, :2], xytext=(4, 5),
                textcoords="offset points", fontsize=7, color=INK_SECONDARY)

    advisories = _advisories(result)
    for proximity in advisories:
        ax.scatter(*proximity.primary_point[:2], marker="D", s=36, facecolor="white",
                   edgecolor=INK_SECONDARY, linewidth=1.2, zorder=4)

    for number, conflict in enumerate(result.conflicts, start=1):
        for trajectory in [primary] + [t for t in others if t.flight_id == conflict.flight_id]:
            track = _track(trajectory, conflict.t_enter, conflict.t_exit)
            ax.plot(track[:, 0], track[:, 1], color=CONFLICT_COLOR, lw=6, alpha=0.30,
                    solid_capstyle="round", zorder=1)
        x, y, _ = conflict.primary_position
        ax.add_patch(Circle((x, y), result.safety_buffer, fill=False, edgecolor=CONFLICT_COLOR,
                            lw=1.0, ls="--", zorder=4))
        ax.scatter(x, y, marker="X", s=90, color=CONFLICT_COLOR, edgecolor="white",
                   linewidth=1.2, zorder=5)
        ax.annotate(f"C{number}", (x, y), xytext=(7, 7), textcoords="offset points",
                    fontsize=9, fontweight="bold", color=INK)

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_aspect("equal", adjustable="datalim")

    handles, _ = ax.get_legend_handles_labels()
    if result.conflicts:
        handles += [
            Line2D([], [], marker="X", ls="", color=CONFLICT_COLOR, markeredgecolor="white",
                   ms=9, label="Conflict (closest approach)"),
            Line2D([], [], color=CONFLICT_COLOR, lw=6, alpha=0.3, label="Path during conflict"),
            Line2D([], [], color=CONFLICT_COLOR, lw=1, ls="--",
                   label=f"Safety buffer ({result.safety_buffer:g} m)"),
        ]
    if advisories:
        handles.append(Line2D([], [], marker="D", ls="", markerfacecolor="white",
                              markeredgecolor=INK_SECONDARY, label="Route crossing (advisory)"))
    ax.legend(handles=handles, loc="best")


def _draw_3d_view(ax, primary, others, colors, result: DeconflictionResult) -> None:
    ax.set_title("3D view (x–y–altitude)")
    for trajectory in others:
        ax.plot(*trajectory.points.T, "-o", color=colors[trajectory.flight_id], lw=1.8, ms=3,
                label=trajectory.flight_id)
        ax.text(*trajectory.points[0], f" {trajectory.flight_id}", fontsize=7, color=INK_SECONDARY)
    ax.plot(*primary.points.T, "-o", color=PRIMARY_COLOR, lw=2.4, ms=4, label=primary.flight_id)
    for number, conflict in enumerate(result.conflicts, start=1):
        ax.plot(*_track(primary, conflict.t_enter, conflict.t_exit).T, color=CONFLICT_COLOR,
                lw=6, alpha=0.35)
        ax.scatter(*conflict.primary_position, marker="X", s=90, color=CONFLICT_COLOR,
                   edgecolor="white", linewidth=1.2, depthshade=False)
        ax.text(*conflict.primary_position, f"  C{number}", fontsize=9, fontweight="bold", color=INK)
    _set_3d_limits(ax, np.vstack([primary.points] + [t.points for t in others]), result.safety_buffer)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("altitude (m)")
    ax.legend(loc="upper left")


def _draw_separation(ax, primary, others, colors, result: DeconflictionResult) -> None:
    buffer = result.safety_buffer
    y_max = 5 * buffer
    ax.set_title(f"Separation from {primary.flight_id} over time")
    hidden = []
    for trajectory in others:
        start = max(primary.t_start, trajectory.t_start)
        end = min(primary.t_end, trajectory.t_end)
        if start > end:
            hidden.append(f"{trajectory.flight_id} (never airborne together)")
            continue
        times = np.linspace(start, end, 800)
        separation = np.linalg.norm(primary.positions_at(times) - trajectory.positions_at(times), axis=1)
        if separation.min() > y_max:
            hidden.append(f"{trajectory.flight_id} (always > {y_max:g} m)")
            continue
        ax.plot(times, separation, color=colors[trajectory.flight_id], lw=2, label=trajectory.flight_id)

    ax.axhline(buffer, color=INK_SECONDARY, lw=1, ls="--", label=f"Safety buffer ({buffer:g} m)")

    span = primary.t_end - primary.t_start
    for number, conflict in enumerate(result.conflicts, start=1):
        ax.axvspan(conflict.t_enter, conflict.t_exit, color=CONFLICT_COLOR, alpha=0.12, lw=0,
                   label="Conflict interval" if number == 1 else None)
        ax.scatter(conflict.t_closest, conflict.min_distance, marker="X", s=80, color=CONFLICT_COLOR,
                   edgecolor="white", linewidth=1.2, zorder=5)
        near_right_edge = conflict.t_closest > primary.t_start + 0.75 * span
        ax.annotate(f"C{number}: {conflict.min_distance:.1f} m\n"
                    f"t={conflict.t_enter:.1f}–{conflict.t_exit:.1f} s",
                    (conflict.t_closest, conflict.min_distance),
                    xytext=(-8, 8) if near_right_edge else (8, 8), textcoords="offset points",
                    ha="right" if near_right_edge else "left", fontsize=8, color=INK)

    ax.set_xlim(primary.t_start, primary.t_end)
    ax.set_ylim(0, y_max)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("separation (m)")
    ax.legend(loc="upper left")
    if hidden:
        ax.text(0.99, 0.98, "Not shown: " + ", ".join(hidden), transform=ax.transAxes,
                ha="right", va="top", fontsize=7, color=INK_SECONDARY, wrap=True)


def _draw_space_time(ax, primary, others, colors, result: DeconflictionResult) -> None:
    ax.set_title("Space–time view (x–y–time)")
    for trajectory in others:
        ax.plot(trajectory.points[:, 0], trajectory.points[:, 1], trajectory.times,
                color=colors[trajectory.flight_id], lw=1.8, label=trajectory.flight_id)
    ax.plot(primary.points[:, 0], primary.points[:, 1], primary.times, color=PRIMARY_COLOR,
            lw=2.4, label=primary.flight_id)
    for conflict in result.conflicts:
        times = np.linspace(conflict.t_enter, conflict.t_exit, 60)
        track = primary.positions_at(times)
        ax.plot(track[:, 0], track[:, 1], times, color=CONFLICT_COLOR, lw=6, alpha=0.4)
        x, y, _ = conflict.primary_position
        ax.scatter(x, y, conflict.t_closest, marker="X", s=80, color=CONFLICT_COLOR,
                   edgecolor="white", linewidth=1.2, depthshade=False)
    _set_3d_limits(ax, np.vstack([primary.points] + [t.points for t in others]),
                   result.safety_buffer, z_is_time=True)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("time (s)")
    ax.legend(loc="upper left")


def render_scenario_figure(scenario: Scenario, result: DeconflictionResult, path: PathLike) -> Path:
    """Save the four-panel summary figure of a checked scenario as a PNG."""
    path = Path(path)
    primary, others = _trajectories(scenario)
    colors = flight_colors(scenario)

    with mpl.rc_context(STYLE):
        fig = Figure(figsize=(15, 12.5))
        grid = fig.add_gridspec(2, 2, top=0.86, bottom=0.05, left=0.05, right=0.97,
                                hspace=0.25, wspace=0.15)
        _draw_plan_view(fig.add_subplot(grid[0, 0]), primary, others, colors, result)
        _draw_3d_view(fig.add_subplot(grid[0, 1], projection="3d"), primary, others, colors, result)
        _draw_separation(fig.add_subplot(grid[1, 0]), primary, others, colors, result)
        _draw_space_time(fig.add_subplot(grid[1, 1], projection="3d"), primary, others, colors, result)

        status_text, status_color = _status_line(result)
        fig.text(0.05, 0.965, scenario.name, fontsize=16, fontweight="bold", color=INK)
        fig.text(0.05, 0.94, status_text, fontsize=12, fontweight="bold", color=status_color)
        if scenario.description:
            fig.text(0.05, 0.925, textwrap.fill(scenario.description, 190), fontsize=9,
                     color=INK_SECONDARY, va="top")
        path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=100)
    return path


# --------------------------------------------------------------- animation
def animation_times(
    t_start: float, t_end: float, conflicts: Sequence[Conflict], frames: int = 120,
    slow_motion_frames: int = 16,
) -> np.ndarray:
    """
    Frame times for the animation: evenly spaced, plus extra frames during each
    conflict so short conflicts are never skipped.
    """
    times = [np.linspace(t_start, t_end, frames)]
    for conflict in conflicts:
        times.append(np.linspace(conflict.t_enter, conflict.t_exit, slow_motion_frames))
    return np.unique(np.concatenate(times))


def render_animation(
    scenario: Scenario, result: DeconflictionResult, path: PathLike,
    frames: int = 120, fps: int = 15, dpi: int = 75, trail_seconds: Optional[float] = None,
) -> Path:
    """
    Save a GIF of every drone moving through 3D space over time.

    The camera turns slowly so altitude differences are easy to see. While a
    conflict is active, a red line joins the two drones and the caption names
    the flight and the current separation.
    """
    path = Path(path)
    primary, others = _trajectories(scenario)
    colors = flight_colors(scenario)
    everyone = [primary] + others
    t_start = min(t.t_start for t in everyone)
    t_end = max(t.t_end for t in everyone)
    times = animation_times(t_start, t_end, result.conflicts, frames)
    trail = trail_seconds if trail_seconds is not None else (t_end - t_start) * 0.15

    with mpl.rc_context(STYLE):
        fig = Figure(figsize=(8.4, 6.6))
        ax = fig.add_axes([0.0, 0.02, 0.78, 0.84], projection="3d")
        _set_3d_limits(ax, np.vstack([t.points for t in everyone]), result.safety_buffer)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_zlabel("altitude (m)")

        # Red ring around the primary drone while a conflict is active.
        ring, = ax.plot([], [], [], "o", ms=22, markerfacecolor="none",
                        markeredgecolor=CONFLICT_COLOR, markeredgewidth=2)
        markers, trails, links = {}, {}, {}
        for trajectory in everyone:
            color = colors[trajectory.flight_id]
            is_primary = trajectory is primary
            ax.plot(*trajectory.points.T, color=color, lw=1, alpha=0.25)          # planned route
            trails[trajectory.flight_id], = ax.plot([], [], [], color=color, lw=2.4 if is_primary else 1.8)
            markers[trajectory.flight_id], = ax.plot(
                [], [], [], "o", color=color, ms=9 if is_primary else 7,
                markeredgecolor="white", markeredgewidth=1.2, label=trajectory.flight_id)
            if not is_primary:
                links[trajectory.flight_id], = ax.plot([], [], [], color=CONFLICT_COLOR, lw=2.5)
        handles = [markers[t.flight_id] for t in everyone]
        if result.conflicts:
            handles.append(Line2D([], [], color=CONFLICT_COLOR, lw=2.5, marker="o", ms=10,
                                  markerfacecolor="none", label="Conflict in progress"))
        fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(0.77, 0.80))

        title = fig.text(0.04, 0.95, "", fontsize=13, fontweight="bold", color=INK)
        caption = fig.text(0.04, 0.905, "", fontsize=10, fontweight="bold")
        fig.text(0.04, 0.975, scenario.name, fontsize=9, color=INK_SECONDARY)

        def update(frame: int):
            t = times[frame]
            positions = {}
            for trajectory in everyone:
                flight_id = trajectory.flight_id
                position = trajectory.positions_at([t])[0]
                positions[flight_id] = position
                if np.isnan(position).any():
                    markers[flight_id].set_data_3d([], [], [])
                else:
                    markers[flight_id].set_data_3d([position[0]], [position[1]], [position[2]])
                history = trajectory.positions_at(np.linspace(max(t - trail, t_start), t, 30))
                history = history[~np.isnan(history).any(axis=1)]
                trails[flight_id].set_data_3d(history[:, 0], history[:, 1], history[:, 2])

            active = [c for c in result.conflicts if c.t_enter <= t <= c.t_exit]
            active_ids = {c.flight_id for c in active}
            for flight_id, link in links.items():
                if flight_id in active_ids:
                    a, b = positions[primary.flight_id], positions[flight_id]
                    link.set_data_3d([a[0], b[0]], [a[1], b[1]], [a[2], b[2]])
                else:
                    link.set_data_3d([], [], [])

            primary_now = positions[primary.flight_id]
            if active and not np.isnan(primary_now).any():
                ring.set_data_3d([primary_now[0]], [primary_now[1]], [primary_now[2]])
            else:
                ring.set_data_3d([], [], [])

            title.set_text(f"t = {t:6.1f} s")
            if active:
                parts = []
                for c in active:
                    gap = np.linalg.norm(positions[primary.flight_id] - positions[c.flight_id])
                    parts.append(f"{c.flight_id} at {gap:.1f} m")
                caption.set_text(f"✖ CONFLICT (slow motion): {', '.join(parts)}")
                caption.set_color(CONFLICT_COLOR)
            else:
                caption.set_text(_status_line(result)[0] if frame == len(times) - 1
                                 else f"Safety buffer {result.safety_buffer:g} m")
                caption.set_color(INK_SECONDARY if frame < len(times) - 1 else _status_line(result)[1])
            ax.view_init(elev=24, azim=-65 + 50 * frame / max(1, len(times) - 1))
            return []

        movie = animation.FuncAnimation(fig, update, frames=len(times), blit=False)
        path.parent.mkdir(parents=True, exist_ok=True)
        movie.save(str(path), writer=animation.PillowWriter(fps=fps), dpi=dpi)
    return path
