# Team B — section 5 report (draft, awaiting Team A answers)

Status date: 15 December 2026
Branch: `feature/section-5-5-closure` (from `team-b`)
Evidence level: L2 for every result below. L3 and L4 are not claimed.

This text is the draft of Team B's part of section 5. Values that Team A must
confirm are marked **`[A-5.x-y]`** with the input ID from
`docs/TEAM_B_INPUTS_FROM_TEAM_A.md`. When an answer arrives, change the value in
`config/team_b_settings.json`, run the tests, and remove the marker.

---

## 5.1 Map and conflict model

The repository had no map code in `main` or `team-b`, so Team B rebuilt the map
from the documented arena description. This is a rebuild, not a recovered
Phase I implementation.

| Fact | Value |
| --- | --- |
| Map version | `ants-arena-v1` |
| Arena | 1.65 m x 2.55 m (about 1.7 m x 2.5 m), 0.15 m cells **`[A-5.1-1]`** |
| Axes | +X along the 11-cell (1.65 m) side, +Y along the 17-cell (2.55 m) side **`[A-5.1-1]`** |
| Walkable cells | 75 of 187 |
| Obstacles | 112 cells |
| Topometric nodes | 27 |
| Topometric edges | 32 |
| Stations | 9 **`[A-5.1-3]`** |
| Intersections | 12 |
| Edge travel ticks | 6, 12, 18, 24 |
| One node per tick | false |
| Tick | 100 ms, 0.25 m/s, 0.15 m cells, 6 ticks/cell, 40 ticks/m, dwell 1 tick **`[A-5.1-5]`** |

The control path and the planner now both use 0.25 m/s, as the Zeroth review
proposes. The code, tests, benchmark and comparison were re-run at this scale;
Team A must still confirm the values in A-5.1-1 and A-5.1-5. See
`docs/DOCUMENT_ALIGNMENT.md`.

Conflict kinds and ownership:

| Kind | Meaning | Handling |
| --- | --- | --- |
| VERTEX | same node at the same tick | CBS branches |
| EDGE | opposite directions, overlapping intervals | CBS branches |
| CORRIDOR | same exclusive zone, overlapping intervals | reported; execution manager owns the reservation **`[A-5.1-6]`** |
| PARKED | a stopped rover sits on a used node | routed around as a blocked node |

Edge constraints block the whole traversal interval, not one tick, because edge
times differ.

`python -m planning.verify_maps` prints the same numbers. Tests:
`planning/tests/test_maps.py`.

## 5.2 Task allocation

Base cost is `travel to pickup + pickup to drop-off + 1 dwell tick`, in ticks,
assigned with the Hungarian method (`scipy.optimize.linear_sum_assignment`).
The tests compare the result with brute force on random 3 x 3 instances.

The cost has no battery term and no priority term. Those rules are still open
inputs **`[A-5.2-1]` `[A-5.2-2]`**, so the allocator does not use them and no
battery-aware allocation is claimed. A task keeps its `priority` value for the
record. The cost matrix holds travel plus dwell only.

Re-allocation follows one bounded rule **`[A-5.2-3]`**: only a rover fault moves
a task, a task moves at most 2 times, and a task that finds no safe free rover is
reported, not kept on the faulted rover.

Every assignment records its cost in ticks and a reason that names the cost
terms.

## 5.3 Planning

- Space-Time A* searches `(node, tick)` states. Waiting is an explicit action.
- CBS branches on the first vertex or edge conflict and replans only the
  affected rovers.
- A CBS timeout or node-limit hit returns a validated prioritised plan or a safe
  hold. It never marks a partial plan as `SUCCESS`.
- Statuses: `SUCCESS`, `NO_PATH`, `TIMEOUT`, `INVALID_INPUT`. Only `SUCCESS`
  with waypoints is executable. Every replan makes a new `plan_id`.

Documented settings that had to change:

| Reported | Implemented | Why |
| --- | --- | --- |
| A* horizon 200 ticks | 3 x free route + 200, minimum 200 **`[A-5.3-1]`** | 200 ticks covers about 5 m; waiting for other rovers can exceed a fixed 200 ticks |
| CBS node limit 3 000 | 3 000 **`[A-5.3-2]`** | unchanged |
| Offline limit 60 s | 60 s | S8 scaling runs use 10 s |

Fallback repair, added to remove the S8 timeout:

1. Retry the blocked rover with +200, +600 and +1400 extra ticks of horizon.
2. Promote the blocked rover to the front and replan, up to 6 rounds.
3. Try the shortest-first order once when promotion cannot help.

Replan policy **`[A-5.3-3]`** (`planning/replanning.py`): a stale pose, 40 blocked
ticks, a fault, a new task, an operator request or a failed plan asks for a
replan. Two replans are at least 20 ticks apart, except after a fault. A failed
plan is retried at most twice. **`[A-5.3-6]`** (clock owner) is still open.

The plan contract is `plan_id`, `map_version`, `robot_id`, `task_id`, `status`,
ordered `waypoints` (`node_id`, `x_m`, `y_m`, `planned_tick`) and `metadata`.

## 5.4 Evaluation

Command:

```bash
python -m planning.benchmark --seeds 20 --repeats 5 --out docs/TEAM_B_BENCHMARKS.md
```

Latest run, on the machine named in the benchmark record:

| Scenario | Robots | Runs | Success | p50 solve s | Fallbacks |
| --- | --- | --- | --- | --- | --- |
| S1 | 2 | 5 | 1.00 | 0.0520 | 0 |
| S2 | 2 | 5 | 1.00 | 0.0008 | 0 |
| S3 | 3 | 5 | 1.00 | 1.1758 | 5 |
| S4 | 6 | 5 | 1.00 | 0.7911 | 5 |
| S5 | 4 | 5 | 1.00 | 0.0002 | 0 |
| S6 | 1 | 5 | 1.00 | 0.0005 | 0 |
| S7 | 4 | 100 | 1.00 | 0.0003 | 0 |
| S8-3 | 3 | 1 | 1.00 | 0.0006 | 0 |
| S8-4 | 4 | 1 | 1.00 | 0.0013 | 0 |
| S8-6 | 6 | 1 | 1.00 | 0.1173 | 0 |
| S8-8 | 8 | 1 | 1.00 | 0.8294 | 0 |
| S8-10 | 10 | 1 | 1.00 | 1.3357 | 1 |

Limits of these numbers:

- All runs are Python simulation (L2). There is no HIL or physical run.
- Each S8 scale has one run, so its 95 % interval is 0.21–1.00. That is not
  evidence of a reliable 10-rover fleet.
- Solve times are machine-relative.
- The original scenario set and the source of 38/48 = 79.2 % and 2.3x are not in
  the repository, so Team B does not reproduce or endorse them **`[A-5.4-1]`**.
- Acceptance thresholds, a HIL slot and the test case list are still open
  **`[A-5.4-3]` `[A-5.4-4]` `[A-5.4-5]`**.

### Planner comparison

Section 5.4 asks for independent A*, prioritised planning, grid-CBS and
topometric CBS on the same maps, seeds and task sets. The run is reproducible:

```bash
python -m planning.comparison --seeds 20 --repeats 5 \
    --out docs/TEAM_B_PLANNER_COMPARISON.md
```

The full tables are in `docs/TEAM_B_PLANNER_COMPARISON.md`. Totals over 135
instances per planner (S1 to S6 with 5 repeats, S7 with 20 seeds x 5 repeats,
S8 at 3/4/6/8/10 rovers):

| Planner | Map | Success | 95% CI | p50 s | p95 s | Expansions med/p95 | Fallbacks |
| --- | --- | --- | --- | --- | --- | --- | --- |
| independent A* | topometric | 0.59 | 0.51-0.67 | 0.0002 | 0.0005 | 22 / 126 | 0 |
| prioritised | topometric | 1.00 | 0.97-1.00 | 0.0005 | 0.0030 | 0 / 0 | 135 |
| topometric CBS | topometric | 1.00 | 0.97-1.00 | 0.0003 | 0.9143 | 32 / 152 908 | 11 |
| grid CBS | grid | 1.00 | 0.97-1.00 | 0.0010 | 0.4405 | 130 / 42 912 | 6 |

A run counts as a success only when every rover has a route **and** no vertex
or edge conflict remains. Independent A* found a route for every rover in every
run, but 55 of its 135 runs left a vertex or edge conflict, so it is not a safe
planner. The three coordinated planners solved all 135 instances; the
prioritised planner always reported `fallback_used`, topometric CBS used the
fallback on 11 runs, and grid CBS on 6 runs.

Neither map is faster in every case. Topometric CBS is faster than grid CBS on
S1 (0.050 s against 0.171 s) and slower on S3 (1.068 s against 0.030 s). One wide
graph edge is one search step, but it also hides the intermediate cells that a
conflict can occur in, so the comparison does not show one map as better.

This is L2 evidence only. It does not show CBS superiority or scalability, and
it does not replace the earlier 38/48 and 2.3x figures, whose source is still
missing **`[A-5.4-1]`**.

## 5.5 Digital Twin dashboard

The dashboard is an operator viewer. It shows the arena, rovers, pose quality,
tasks, active and superseded plans, zone reservations, planner status and the
event feed. It does not send wheel commands.

| Feature | State |
| --- | --- |
| WebSocket state at 2 Hz | working |
| REST task and replan commands | working |
| Pose quality VALID/DEGRADED/STALE/INVALID | working, thresholds **`[A-5.5-2]`** |
| Saved log | `/api/log.csv`, `/api/tasks.csv`, `/api/log.json` |
| Fault, safety state, telemetry age | shown per rover in the rover table |
| Task cost and reason | shown per task in the task table |
| Operator actions | hold, resume, clear fault, ESTOP and ESTOP reset over HTTP |
| Access control | optional token in `ANTS_DASHBOARD_TOKEN`; writes and WebSocket need it **`[A-5.5-3]`** |
| Live rover data | read-only UDP telemetry on port 5005 updates the twin; the packet has no pose fields, so external pose stays STALE **`[A-5.5-1]`**; `--hil` uses mock rover truth |
| Replay view | `/api/replay` and the Replay panel: rover tracks, time slider, events at the chosen frame (simulation only) |
| Frontend automated tests | not present |
| Deployment | not done |

Task and plan requests are separate from rover control: the page has no
wheel-command path.

## Evidence by level

| Level | Meaning | What Team B has |
| --- | --- | --- |
| L0 | designed | section 5 design and contracts |
| L1 | implemented | `planning/`, `backend/app/`, `frontend/` |
| L2 | simulation-tested | 390 Python tests, S1–S8 benchmark, dashboard API tests, replay test |
| L3 | HIL-tested | none **`[A-5.4-3]`** |
| L4 | physically tested | none |

## Open inputs from Team A

| ID | Question | Effect when answered |
| --- | --- | --- |
| A-5.1-1, -2, -3, -4, -5 | map geometry, free cells, stations, map file, tick | update `config/team_b_settings.json` and, if geometry differs, `planning/maps.py` |
| A-5.1-6 | zone reservation owner | pick CBS or execution manager |
| A-5.2-1, -2, -3 | battery, priority, re-allocation rules | update the allocation block and tests |
| A-5.3-1, -2 | horizon and CBS/fallback approval | remove the deviation row |
| A-5.3-3, -6 | replan triggers and clock owner | update the replanning block |
| A-5.4-1, -3, -4, -5 | scenario data, HIL, thresholds, demo cases | add L3 evidence and pass/fail marks |
| A-5.5-1, -3, -4, -5 | live pose source, access, write rights, log | add the pose source and set rights |
| A-X-3 | report text split | merge this draft with Team A's text |

## Sign-off

| Item | Team B | Team A | Date |
| --- | --- | --- | --- |
| Map `ants-arena-v1` | rebuilt and tested | pending | |
| Allocation defaults | stated and tested | pending | |
| Horizon and CBS limit | deviation recorded | pending | |
| Benchmark set | S1–S8 simulation | pending | |
| Dashboard access rule | token optional | pending | |
