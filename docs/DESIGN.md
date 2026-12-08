# Design and Reflection

This document explains how the deconfliction system is built, why it is built
that way, how it is tested, and what it would take to run it for tens of
thousands of real drones.

---

## 1. Architecture

The code is a single Python package, `uav_deconfliction`. Each module has one job,
and data flows in one direction:

```
 scenario JSON ──► data_loader ──► Mission (models) ──► Trajectory (4D path)
                                                            │
                         ┌──────────────────────────────────┤
                         ▼                                  ▼
                 spatial  (route proximity)      temporal (conflict intervals)
                         │                                  │
                         └───────────► engine ◄─────────────┘
                                         │   DeconflictionResult
                         ┌───────────────┼──────────────────┐
                         ▼               ▼                  ▼
                   explain() text    to_dict() JSON    visualization (PNG / GIF)
```

| Module | Responsibility | Depends on |
|---|---|---|
| `models.py` | `Waypoint`, `Mission`, validation, timing model | nothing |
| `geometry.py` | Segment–segment distance, closest approach, time-within-radius | NumPy |
| `trajectory.py` | Mission → piecewise-linear path in 3D + time | models |
| `spatial.py` | Where routes come close, ignoring time | geometry, trajectory |
| `temporal.py` | When drones are close at the *same* time (exact intervals) | geometry, trajectory |
| `engine.py` | Service API, decision rule, explanations | all of the above |
| `data_loader.py` | JSON scenarios in and out | models |
| `visualization.py` | Figures and 4D animation, drawn from the result | engine, trajectory |
| `cli.py` | Command line: run scenarios, write outputs, exit codes | everything |

The geometry module knows nothing about drones, and the engine knows nothing
about plotting. The plots never recompute conflicts: every time and distance
they show comes from the engine's result, so what you see is what was decided.

---

## 2. Key design decisions

### 2.1 A mission becomes a 4D trajectory first
A `Mission` describes intent: waypoints plus a time window. Before any check,
it is turned into a `Trajectory`, a list of `(time, position)` breakpoints with
straight-line motion between them. The timing model is applied in exactly one
place:

* **Default: constant speed.** Each segment gets a share of the time window in
  proportion to its length. The original version gave every segment the *same*
  time, which made a drone fly faster on long legs than on short ones.
* **Optional `waypoint_times`** give exact arrival times. They allow variable
  speed and hovering (repeat a waypoint with a later time). Scenario 05 uses
  this for an inspection drone that hovers for 25 s.
* **A single waypoint** means the drone hovers there for the whole window. The
  original code crashed on this case with a division by zero.

### 2.2 Exact conflict intervals instead of time sampling
The first version stepped through time in 0.1 s increments and compared
positions. That approach has three problems:

1. **Missed conflicts.** Two drones at 200 m/s move 20 m between samples, so
   they can pass through each other's buffer unseen. A test reproduces this.
2. **Cost tied to the time step.** Halving the step doubles the work.
3. **Noisy output.** One encounter produced dozens of entries, one per sample.

The new check is exact. Between consecutive breakpoints of the two flights,
both drones move linearly, so their separation is a linear function of time and
its squared length is a quadratic. Solving that quadratic gives the exact entry
and exit times (section 4). The cost depends only on the number of waypoints,
and each encounter is reported once, as an interval
`[t_enter, t_exit]` with its closest approach.

### 2.3 A conflict means "too close at the same time"
Routes that cross are only dangerous if the drones are there together. The
system therefore keeps two separate results:

* **Conflicts** come from the temporal check, and they alone decide the status.
* **Path proximities** come from the spatial check. They are reported as
  *advisories* (for example "your route crosses DELIVERY-05's route, but never
  at the same time; closest actual separation 42.4 m").

In the original version a route crossing on its own produced
`conflict detected`, even when the other drone passed hours earlier. That made
the time check irrelevant.

### 2.4 Fail closed
The service is the final authority, so it must never answer "clear" when it is
unsure. Any invalid input gives `Status.INVALID` with a list of reasons. This
covers a bad primary mission, a bad flight in the schedule, duplicate IDs, a
non-finite coordinate or a non-positive buffer. Registering several flights at
once is all-or-nothing.

### 2.5 Smaller details
* **The boundary is allowed.** A separation exactly equal to the buffer is not a
  conflict (`distance < buffer`). A test fixes this rule so it cannot change by
  accident.
* **First come, first served.** `approve_mission()` checks a plan against the
  registered schedule and registers it only if it is clear. A second drone that
  wants the same corridor at the same time is then refused.
* **A bounding-box test runs first.** Flights whose routes cannot come within
  the buffer are skipped before any segment math.
* **Colour carries identity, never meaning alone.** Plot colours follow a fixed,
  colour-blind-checked order. Flights are also labelled directly, and the status
  is shown with an icon and text.

---

## 3. Spatial check

For every pair of segments (one primary, one other), `closest_points_between_segments`
finds the closest points by minimising `|P(s) − Q(t)|` with `s, t ∈ [0, 1]`.
It uses the standard method from Ericson, *Real-Time Collision Detection*,
section 5.1.9:

1. Solve the 2×2 linear system for the closest points of the two infinite lines.
2. Clamp `s` to `[0, 1]`, recompute `t` for that `s`, and clamp `t`. If `t` was
   clamped, recompute `s`.
3. Handle the special cases: parallel segments (the system is singular) and
   segments of zero length.

The original implementation computed `s` and `t` separately, each as a
projection of the other segment's *start point*. For two segments that cross at
an angle it returned 2.77 instead of 0. When one segment was a single point, it
compared endpoints only, so a point 0.1 m from the middle of a segment came out
as 5 m away. Both cases are now tests, and 300 random segment pairs are checked
against brute-force sampling.

---

## 4. Temporal check

Inside one piece `[t₀, t₁]` of the shared time window:

```
separation(s) = d₀ + v·s,     s ∈ [0, L],  L = t₁ − t₀
d₀ = primary(t₀) − other(t₀)                 offset at the start of the piece
v  = (separation(t₁) − d₀) / L               relative velocity
```

The drones are in conflict when `|d₀ + v·s|² < r²`, which expands to

```
(v·v) s² + 2 (d₀·v) s + (d₀·d₀ − r²) < 0
```

* If `v·v ≈ 0` (no relative motion), the separation is constant: either the
  whole piece is a conflict or none of it is.
* Otherwise, the roots of the quadratic give the entry and exit times. They are
  clipped to `[0, L]`. The roots are computed with the numerically stable form
  `q = −½(b + sign(b)√disc)`, so there is no cancellation when the drones only
  just touch.
* The closest approach is at `s* = clamp(−d₀·v / v·v, 0, L)`.

Pieces that touch at a breakpoint are merged, so one encounter is one conflict
even if either drone turns during it. If the two time windows only touch at a
single instant (one drone lands where the other takes off), that instant is
checked as well.

**Cost:** `O(P + S)` pieces for one pair of flights, and `O(F·(P + S))` for a
query against `F` flights. The spatial advisory check costs `O(P·S)` per flight
that passes the bounding-box test.

---

## 5. Testing strategy

There are 138 automated tests (`pytest`), run in CI on Linux (Python 3.12 and
3.14) and Windows (Python 3.9 and 3.12).

| Layer | What is tested |
|---|---|
| **Geometry** | Known answers (crossing, parallel, collinear, skew, degenerate). The two bugs of the original version, written as tests. 300 random segment pairs checked against brute force. |
| **Models** | 17 invalid-input cases, each with its expected error message. Constant-speed and explicit timing. Hovering. |
| **Trajectory** | Positions at and between waypoints. Outside the window. Zero-length segments. Hovering. |
| **Temporal** | Exact head-on interval (4.5–5.5 s, derived by hand). Fast drones between the old sample times. Separation exactly equal to the buffer. Altitude separation. Windows touching at one instant. Merging across waypoint times. Two encounters with the same flight. |
| **Property test** | 150 random mission pairs: the exact intervals must agree with 4,001-point dense sampling. No missed conflicts, no false ones, and the minimum separation is never above the sampled minimum. |
| **Engine** | Each status. Fail-closed cases. Duplicate IDs. Registration (including all-or-nothing). `approve_mission`. Sorting. JSON output. |
| **Scenarios** | Every bundled scenario must keep its documented `expected_status` (a regression test). |
| **Visualization and CLI** | Figures and GIFs render. Frames are added during conflicts. Colour order is stable. Exit codes and JSON output. |

### Edge cases covered
| Edge case | Behaviour |
|---|---|
| Single-waypoint mission | Hovers for the whole window |
| Repeated waypoints | Zero-length segments are removed from the trajectory |
| Separation exactly equal to the buffer | Not a conflict |
| Time windows do not overlap | No conflict; "never airborne at the same time" |
| Windows touch at one instant | That instant is checked |
| Very fast drones | Caught exactly (no sampling) |
| Drones moving in parallel at constant separation | One conflict for the whole overlap, or none |
| Empty schedule | Clear |
| NaN, inf, `bool` or text as a number | Invalid input (never clear) |
| Unknown or duplicate flight IDs | Invalid input |
| Malformed JSON or missing keys | `ScenarioFormatError` naming the file and the field |

---

## 6. Scaling to tens of thousands of drones

The current system is a single process holding every flight in memory, and each
query compares against every registered flight (after a bounding-box test). That
is fine for hundreds of flights. A national service with tens of thousands of
active drones, and many more plans filed each day, needs the following changes.

### 6.1 Avoid comparing every pair: a 4D index
Most flights are far away from any given mission in space or in time. Index
every trajectory by **space–time cells**: a horizontal grid (for example H3 or
geohash cells), altitude bands, and time buckets. Each trajectory segment is
inserted into every cell it sweeps, grown by the buffer. A query reads only the
cells that its own trajectory touches and runs the exact pairwise check on those
candidates alone. This turns `O(F)` comparisons per query into roughly
`O(local traffic)`. A 4D R-tree over segment boxes is an alternative.

### 6.2 Partition the airspace
Shard the index by geographic region, with each shard owned by a group of
stateless query workers. Flights that cross a shard border are written to both
shards (a "halo" one buffer wide). Queries are routed to the shards their
bounding box touches and the results are merged. Hot regions such as city
centres get smaller shards.

### 6.3 Ingest data as a stream
Plan submissions, amendments, cancellations and live telemetry arrive as events
on a durable log such as Kafka. Index builders consume the log, so the index can
be rebuilt by replaying it after a failure. Events carry idempotency keys and
version numbers, so a retried or duplicate submission does not register a plan
twice.

### 6.4 Approve plans safely when they arrive together
Two operators can file conflicting plans at the same moment, and both could
pass a check that runs before either is stored. Approval must therefore
**check and reserve atomically**. One way is to reserve the space–time cells a
plan uses with a compare-and-set transaction, rejecting the plan if another
reservation changed those cells in the meantime. Another is to make one writer
per shard the only path that approves plans. This is the distributed version of
`approve_mission()`.

### 6.5 Fault tolerance
* Replicate the index and the log. Losing a worker must not lose plans.
* **Fail closed everywhere.** A timeout, a missing shard or stale data must give
  "cannot approve now", never "clear".
* Use health checks, back-pressure, and latency targets (for example p99 under
  one second per query) with alerts.
* Make checks deterministic, so any decision can be replayed from the log for
  audits and incident analysis.

### 6.6 Real-world data needs more than geometry
* **Coordinates:** convert WGS-84 latitude/longitude/altitude into a local
  east-north-up frame (or ECEF) before the math. The algorithms do not change.
* **Uncertainty:** real drones deviate from plans because of GPS error, wind and
  late departures. The buffer should grow with time since departure and depend
  on the drone's performance class. Alternatively, each plan can be stored as a
  4D volume rather than a line.
* **Conformance monitoring:** compare live telemetry with the approved plan.
  When a drone leaves its plan, re-check everything near it and alert.
* **Static constraints:** no-fly zones, temporary restrictions and terrain can
  be indexed in the same 4D grid.
* **Resolution suggestions:** instead of only rejecting a plan, search for the
  smallest change that clears it: a departure delay, a different altitude band,
  or a speed change.

### 6.7 Performance of the core check
The pairwise check is already linear in the number of waypoints. For batch
workloads it can be vectorised across many candidate pairs at once with NumPy,
compiled with Numba, or moved to a GPU. Its exact output makes it easy to cache
per pair of plan versions.

---

## 7. Known limitations

* Motion between waypoints is a straight line at constant velocity. There is no
  modelling of turns, acceleration or climb performance.
* Plans are treated as exact. Any uncertainty must be absorbed by the buffer.
* Coordinates are flat Cartesian metres, not latitude/longitude.
* The schedule is held in memory in one process (see section 6).
* The service reports conflicts but does not yet suggest how to resolve them.
