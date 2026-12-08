# UAV Strategic Deconfliction in Shared Airspace

[![tests](https://github.com/subhrajit36/UAV_Deconfliction/actions/workflows/tests.yml/badge.svg)](https://github.com/subhrajit36/UAV_Deconfliction/actions/workflows/tests.yml)

A Python service that decides whether a drone's planned waypoint mission is **safe to fly**.
It checks the mission against the flight schedules of other drones in the same airspace,
in **3D space and time**. It answers `clear` or `conflict detected`, and for every conflict
it explains **when**, **where**, **how close** and **with which flight**.

![Busy airspace scenario: plan view, 3D view, separation over time and space–time view](outputs/05_conflict_busy_airspace.png)

---

## Problem Statement

As more drones share the same airspace, every flight needs to be checked before takeoff to make sure it will
not come dangerously close to another drone. This project builds the final safety check that decides whether
a planned mission is safe to fly.

**Scenario.** A drone is scheduled to fly a waypoint mission that must be completed within an overall time
window (`T_start` to `T_end`). Before takeoff, it queries a central deconfliction service. That service holds
the flight schedules of several other drones, whose paths may cross the primary drone's route in both space
and time.

**Inputs**
- **Primary mission:** an ordered list of waypoints `(x, y)`, or `(x, y, z)` with altitude, plus one overall
  time window in which the whole mission must be flown.
- **Other flights:** the waypoints and timings of the other drones, so their trajectories can overlap the
  primary mission in space and time.

**What the system must do**
- **Spatial check:** confirm the primary path never comes within a minimum safety distance of another
  drone's path.
- **Temporal check:** confirm that no other drone is in the same area at the same time during the mission
  window.
- **Conflict explanation:** for every conflict, report where and when it happens and which flight causes it.
- **Query interface:** a simple function that takes the primary mission and returns a status (`clear` or
  `conflict detected`) together with the conflict details.
- **Simulation and visualization:** plot the primary mission, the other drones' trajectories and the
  conflicts, for both conflict-free and conflict scenarios.
- **3D space plus time:** support altitude as a third spatial dimension alongside time.

---

## Features

- **Exact spatio-temporal conflict detection.** Conflict entry and exit times are solved analytically
  rather than by stepping through time, so fast drones cannot slip through between samples.
- **3D + time.** Every waypoint has an altitude, so drones crossing at different heights are not
  flagged.
- **Flexible timing.** Constant speed over the mission window by default. Optional per-waypoint times
  allow variable speed and hovering.
- **Clear explanations.** Each conflict is one interval with entry and exit times, the closest approach,
  both drones' positions and the flight ID. Routes that cross at *different* times are reported as
  advisories, not conflicts.
- **Fails closed.** Any invalid input gives `invalid input`, never `clear`.
- **Airspace registry.** Register known flights, check new plans against them, and approve clear plans
  into the schedule (first come, first served).
- **Visualization.** A four-panel figure per scenario (plan view, 3D view, separation over time,
  space–time view) and an animated **4D GIF** that slows down during conflicts.
- **JSON scenarios and a command-line tool.** Results come as text or JSON, with exit codes for
  automation.
- **138 automated tests**, including a property test against brute-force sampling, and CI on Linux and
  Windows.

---

## Quick Start

```bash
git clone https://github.com/subhrajit36/UAV_Deconfliction.git
cd UAV_Deconfliction

python -m venv .venv
# Windows:      .venv\Scripts\activate
# Linux/macOS:  source .venv/bin/activate

pip install -r requirements.txt

python -m uav_deconfliction            # check every scenario in scenarios/
```

Requires Python **3.9+**, `numpy` and `matplotlib`.

The run prints an explanation for each scenario and writes to `outputs/`:

| File | Content |
|---|---|
| `<scenario>.png` | Four-panel summary figure |
| `<scenario>.gif` | 4D animation (3D space + time) |
| `report.txt` | All explanations in one text file |

Example output:

```
=== Conflict: busy airspace survey ===
Mission PRIMARY: CONFLICT DETECTED (safety buffer 10)
  [1] Conflict with INSPECT-01 from t=82.86 to t=88.57 (5.71 s). Closest approach 0.00 at t=85.71: primary at (150.0, 50.0, 40.0), INSPECT-01 at (150.0, 50.0, 40.0).
  [2] Conflict with DELIVERY-12 from t=177.52 to t=180.00 (2.48 s). Closest approach 7.53 at t=178.76: primary at (125.7, 100.0, 40.0), DELIVERY-12 at (120.0, 105.0, 40.0).

=== Clear: time separation ===
Mission PRIMARY: CLEAR (safety buffer 10)
  [advisory] Route crosses DELIVERY-05's route but never at the same time (closest actual separation 42.43 at t=35.00).
```

---

## Demo Scenarios

All scenarios use metres and seconds with a 10 m safety buffer. Each file states its expected result,
and the test suite checks that it does not change.

| # | Scenario | Result | What it shows |
|---|---|---|---|
| 01 | [Altitude separation](scenarios/01_clear_altitude_separated.json) | ✔ clear | Routes cross in plan view at the same moment, but 40 m apart in altitude |
| 02 | [Time separation](scenarios/02_clear_time_separated.json) | ✔ clear | Routes cross at the same altitude 30 s apart: an advisory, not a conflict |
| 03 | [Head-on](scenarios/03_conflict_head_on.json) | ✖ conflict | Opposite directions in one corridor; conflict from 29.04 s to 30.96 s |
| 04 | [Crossing traffic](scenarios/04_conflict_crossing.json) | ✖ conflict | A crossing drone meets the L-shaped route; a high transit flight is ignored correctly |
| 05 | [Busy airspace](scenarios/05_conflict_busy_airspace.json) | ✖ conflict | Survey among 4 drones: a hovering inspector, a crossing delivery, a near miss at 12 m (clear) and a high cargo flight (clear) |

**4D animation** (head-on scenario). The red ring and line mark a conflict in progress, and the
animation slows down while it lasts:

![Head-on conflict animation](outputs/03_conflict_head_on.gif)

The figures and animations for every scenario are in [`outputs/`](outputs/).

---

## Command Line

```bash
python -m uav_deconfliction                                    # all files in scenarios/
python -m uav_deconfliction scenarios/03_conflict_head_on.json # one scenario
python -m uav_deconfliction my_scenarios/ -o results           # another folder / output dir
python -m uav_deconfliction --no-animation                     # PNG figures only (fast)
python -m uav_deconfliction --no-plots --no-animation --json   # JSON results only
```

| Exit code | Meaning |
|---|---|
| `0` | All scenarios checked (and matched `expected_status`, where given) |
| `1` | At least one scenario's status differed from its `expected_status` |
| `2` | A file could not be loaded, or a scenario's safety buffer is invalid |

An invalid mission inside a valid file is not a loading error: it is reported as `invalid input`
in the results.

---

## Python API

```python
from uav_deconfliction import DeconflictionSystem, Mission, Waypoint, check_mission

primary = Mission(
    waypoints=[Waypoint(0, 0, 50), Waypoint(300, 0, 50)],   # x, y, altitude
    t_start=0, t_end=60,
    flight_id="PRIMARY",
)
other = Mission(
    waypoints=[Waypoint(300, 2, 52), Waypoint(0, 2, 52)],
    t_start=0, t_end=60,
    flight_id="DRN-101",
)

# One-call query interface
result = check_mission(primary, [other], safety_buffer=10)
print(result.status)          # conflict detected
print(result.explain())       # human-readable report
for c in result.conflicts:
    print(c.flight_id, c.t_enter, c.t_exit, c.min_distance, c.primary_position)
data = result.to_dict()       # JSON-serialisable

# Or keep an airspace schedule and approve plans into it
service = DeconflictionSystem(safety_buffer=10, flights=[other])
result = service.approve_mission(primary)   # registered only if clear
```

### Result

| Field | Meaning |
|---|---|
| `status` | `Status.CLEAR`, `Status.CONFLICT` or `Status.INVALID` |
| `conflicts` | One `Conflict` per encounter: `flight_id`, `t_enter`, `t_exit`, `t_closest`, `min_distance`, `primary_position`, `other_position` |
| `path_proximities` | Places where the routes come within the buffer, ignoring time (advisories) |
| `separations` | Minimum separation and its time, for each flight that was checked in detail |
| `errors` | Why the input was invalid (when `status` is `INVALID`) |

### Timing model
- By default the drone flies the route at **constant speed** over `[t_start, t_end]`.
- Pass `waypoint_times=[...]` (one time per waypoint, strictly increasing, from `t_start` to `t_end`) for
  exact timing. Repeat a waypoint with a later time to **hover**.
- A mission with a single waypoint hovers there for the whole window.

---

## Scenario File Format

```json
{
  "name": "Head-on conflict",
  "description": "Optional free text.",
  "safety_buffer": 10,
  "expected_status": "conflict detected",
  "primary": {
    "flight_id": "PRIMARY",
    "t_start": 0, "t_end": 60,
    "waypoints": [[0, 0, 50], [300, 0, 50]]
  },
  "flights": [
    {
      "flight_id": "DRN-101",
      "t_start": 0, "t_end": 60,
      "waypoints": [{"x": 300, "y": 2, "z": 52}, {"x": 0, "y": 2, "z": 52}],
      "waypoint_times": [0, 60]
    }
  ]
}
```

Waypoints can be `[x, y]`, `[x, y, z]` or `{"x", "y", "z"}`. A missing `z` means 0.
`expected_status` and `waypoint_times` are optional.

---

## How It Works

1. Each mission is converted into a **4D trajectory**: breakpoints `(time, position)` with
   straight-line motion between them.
2. **Spatial check:** the exact closest points between every pair of route segments
   (Ericson's segment–segment algorithm). Routes within the buffer are reported as advisories.
3. **Temporal check:** the shared time window is split at every waypoint time of both drones. Inside each
   piece both drones move linearly, so `|separation(t)|² < buffer²` is a quadratic. Solving it gives
   the exact **entry and exit times**. Pieces that touch are merged into one conflict.
4. **Decision:** the mission is `conflict detected` if the temporal check finds any conflict, and `clear`
   otherwise. Invalid input always gives `invalid input`.

The full reasoning is in **[docs/DESIGN.md](docs/DESIGN.md)**: design decisions, the maths of both
checks, the testing strategy and edge cases, and how to scale the system to tens of thousands of drones.

---

## Project Structure

```
├── uav_deconfliction/
│   ├── models.py          # Waypoint, Mission, validation, timing model
│   ├── geometry.py        # segment distance, closest approach, time within radius
│   ├── trajectory.py      # Mission → 4D trajectory
│   ├── spatial.py         # route proximity check (time-independent)
│   ├── temporal.py        # exact spatio-temporal conflict intervals
│   ├── engine.py          # DeconflictionSystem, results, explanations
│   ├── data_loader.py     # JSON scenario loading and saving
│   ├── visualization.py   # summary figures and 4D animations
│   └── cli.py             # command-line interface
├── scenarios/             # demo scenarios (JSON)
├── outputs/               # generated figures, animations and report
├── tests/                 # pytest suite
├── docs/DESIGN.md         # design, testing and scalability write-up
├── .github/workflows/     # CI
├── pyproject.toml
├── requirements.txt
└── requirements-dev.txt
```

---

## Running the Tests

```bash
pip install -r requirements-dev.txt
python -m pytest
```

The suite covers:
- the geometry against known answers and brute force
- 17 invalid-input cases
- exact conflict intervals derived by hand
- fast drones, boundary distances, hovering and touching time windows
- a property test of 150 random mission pairs against dense sampling
- every bundled scenario's expected result
- the plots and the command-line tool

---

## Assumptions and Limitations

- Between waypoints, drones move in straight lines at constant velocity. Turns, acceleration and climb
  performance are not modelled.
- Plans are treated as exact. Any position uncertainty (GPS, wind, late departure) must be covered by the
  safety buffer.
- Coordinates are flat Cartesian metres. Latitude and longitude would have to be converted to a local
  frame first.
- The schedule is held in memory in a single process. [docs/DESIGN.md](docs/DESIGN.md) describes the
  architecture needed for large-scale use.
- Conflicts are detected and explained; automatic resolution suggestions are not implemented yet.

---

## Project History

### v1: first version 
- Checked missions with a segment-to-segment distance test (spatial check) and **time-step interpolation**
  every 0.1 s (temporal check).
- Plotted trajectories and conflict points in 2D and 3D with Matplotlib.
- On the test scenarios it raised **129+ conflict flags**.

### v2: updated version
Testing v1 more thoroughly showed where it fell short, and v2 addresses each issue:

| What testing showed in v1 | What v2 does instead |
|---|---|
| One encounter was flagged again at every 0.1 s step, so the 129+ flags described only a few real encounters | Each encounter is reported **once**, as an interval with entry time, exit time and closest approach |
| A path crossing alone counted as a conflict, even when the drones passed at different times | A conflict needs the drones to be close **at the same time**; crossings at different times are advisories |
| Fast drones could pass each other between two samples | Conflict entry and exit times are **calculated exactly**, with no sampling |
| The segment distance was wrong for segments crossing at an angle (2.77 m instead of 0) | Uses the standard closest-points algorithm, checked against brute force |
| Every segment took the same time, whatever its length | Constant speed by default, with optional per-waypoint times and hovering |
| A mission with one waypoint or an empty schedule crashed the program | Both are handled; any invalid input gives `invalid input`, never `clear` |
| No automated tests | 138 pytest tests, including a property test against brute-force sampling, with CI |

v2 also added the four-panel figures, the 4D animations, JSON scenarios, the command-line tool and the
[design document](docs/DESIGN.md). The v1 code is still available in the git history.

---

## License

Released under the [Apache License 2.0](LICENSE).

## Author

Subhrajit Mahana
