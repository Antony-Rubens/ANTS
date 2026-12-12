# Team B — section 5 verification record

This file records what Team B re-ran and verified against the current
repository. Evidence levels follow the project definitions (L0 designed,
L1 implemented, L2 simulation-tested, L3 HIL-tested, L4 physically tested).

## 1. Baseline test run (section 5.1)

Command:

```bash
python -m pytest backend/tests -q
```

Result on the baseline commit before any Team B code (`main` at `577b2c9`,
"Complete Milestone 2 HIL UDP integration"):

- 92 passed, 0 failed, about 1.8 s.
- Python 3.14.7, pytest 9.x, Windows 11.

So the Milestone 2 test count in the project documents (92) reproduces on the
current repository. The Milestone 1 count of 52 is a subset of those tests.

## 2. What the repository actually contains

The repository does **not** contain the Phase I map or planner code. There is
no topometric map, grid map, Hungarian allocation, Space-Time A*, CBS,
prioritised planner, conflict checker or benchmark in `main` or in the
`team-b` branch. The planner figures in the project documents (27 nodes /
32 edges, 75 grid nodes, 38/48 = 79.2 %, 2.3x speedup) therefore had no code
to re-run.

Team B rebuilt the missing planner as the `planning/` package, from the
documented arena description, and states clearly that it is a rebuild, not a
recovery of the original Phase I implementation.

| Item | Status | Evidence |
| --- | --- | --- |
| Backend rover manager | Implemented, tested | 92 tests pass (L2) |
| UDP/HIL mock rovers | Implemented, tested | 92 tests pass (L3 for the Python path only) |
| Topometric map 27 nodes / 32 edges | Rebuilt and tested | `planning/tests/test_maps.py` (L2) |
| Grid map 75 nodes | Rebuilt and tested | `planning/tests/test_maps.py` (L2) |
| Hungarian allocation | Implemented, tested | `planning/tests/test_allocation.py` (L2) |
| Space-Time A* | Implemented, tested | `planning/tests/test_planning.py` (L2) |
| CBS | Implemented, tested | `planning/tests/test_planning.py` (L2) |
| Prioritised fallback | Implemented, tested | `planning/tests/test_planning.py` (L2) |
| Conflict checker | Implemented, tested | `planning/conflicts.py` (L2) |
| Digital Twin dashboard | Implemented, built and started | `frontend/`, `backend/app/dashboard_api.py` (L2) |

No physical, camera or HIL result is claimed here.

## 3. Map facts (section 5.1)

Run `python -m planning.verify_maps`:

```
map_version:              ants-arena-v1
grid nodes:               75
grid obstacles:           112 of 187 cells
topometric nodes:         27
topometric edges:         32
topometric stations:      9
topometric intersections: 12
edge travel ticks:        [20, 40, 60, 80]
one node per tick:        False
tick length:              100 ms
ticks per metre:          20
dwell ticks:              1
```

Both documented counts reproduce: 27 nodes / 32 edges on the topometric map
and 75 nodes on the 11 x 17 cell grid map.

Edge tick semantics: edges are weighted. One cell costs 20 ticks at 0.5 m/s
with a 100 ms tick, so a 1-cell edge costs 20 ticks and a 4-cell edge costs
80 ticks. **One node is not one tick**, and the planner must never assume it.

## 4. Conflicts (section 5.1)

Conflict kinds and their handling are defined in `planning/conflicts.py`
and tested in `planning/tests/test_planning.py`:

| Kind | Meaning | Handling |
| --- | --- | --- |
| VERTEX | same node at the same tick | CBS branches on it |
| EDGE | opposite directions on one edge with overlapping intervals | CBS branches on it |
| CORRIDOR | same exclusive zone with overlapping intervals | reported for zone reservations, not branched on |
| PARKED | a stationary rover sits on a used node | planned around as a blocked node |

Edge constraints block the whole traversal interval, not one tick. With
weighted edges a single-tick block does not stop a second rover entering the
same edge while it is still occupied.

## 5. Allocation cost (section 5.2)

The base cost is `C(i, j) = Dijkstra travel time (start -> pickup) + Dijkstra
travel time (pickup -> drop-off) + 1 dwell tick`, in ticks. The tests compare
the Hungarian result against brute-force optimal assignments on random 3 x 3
instances.

Two extra terms are implemented with **stated defaults**, because Team A has
not supplied the real values yet (`docs/TEAM_B_INPUTS_FROM_TEAM_A.md`, items
A-5.2-1 and A-5.2-2). Both terms are in tick units, so the objective stays in
one unit and the Hungarian algorithm needs no change.

| Term | Default in use | Rule |
| --- | --- | --- |
| Battery | percent 0..100 | A rover must finish the task and reach a charger while keeping 10 % in hand, else the pair is infeasible |
| Use per map leg | 0.35 % per metre | 0.0175 % per tick at 20 ticks/m |
| Reserve | 10 % | kept at the end of the task |
| Low battery | 40 % | below this a rover pays a penalty |
| Battery penalty | 40 ticks maximum | linear from the low limit down to the reserve |
| Charger nodes | `N-1-0` | shown as one corner charger |
| Priority | 0..3 | 30 ticks discount per level, capped at 3 levels |
| Cost floor | 0 ticks | a discount never makes the objective negative |

Every `Assignment` records `base_ticks`, `battery_penalty_ticks`,
`priority_discount_ticks` and `battery_after_percent`, so the report can show
the documented cost and each extra term separately. The dashboard passes each
rover's battery to `allocate`, so a weak rover loses a close call.

These numbers are assumptions, not validated settings. When Team A answers
A-5.2-1 and A-5.2-2, change the constants at the top of
`planning/allocation.py` and re-run the allocation tests. The tests check the
rule (penalty, reserve, discount, cap), not the exact default values.

## 6. Deviations from the reported settings (section 5.3)

| Reported setting | Implementation | Why |
| --- | --- | --- |
| A* horizon 200 ticks | 3 x the free-space route + 200 ticks, minimum 200 | 20 ticks per cell means 200 ticks covers only 10 m of a 17 m arena; a fixed 200-tick horizon returns NO_PATH for reachable stations |
| CBS node limit 3 000 | 3 000 | unchanged |
| Offline evaluation time limit 60 s | 60 s | unchanged; S8 scaling runs use 10 s |
| Dwell 1 tick | 1 tick | unchanged |
| Plan statuses | SUCCESS, NO_PATH, TIMEOUT, INVALID_INPUT | unchanged |

A plan is executable only when its status is SUCCESS and it has waypoints.
Tests assert that a failed plan is never executable and that every replan
creates a new `plan_id`.

## 7. Benchmark (section 5.4)

```bash
python -m planning.benchmark --seeds 20 --repeats 5 --out docs/TEAM_B_BENCHMARKS.md
```

Results are in `docs/TEAM_B_BENCHMARKS.md`. They are L2 software results only.
The earlier 38/48 = 79.2 % figure and the 2.3x figure are not reproduced or
endorsed: the original scenario set is not in the repository.

## 8. S8 fallback repair (sections 5.3 and 5.4)

Two problems were in the S8 result.

1. **Benchmark rows mixed robot counts.** Every S8 scale (3, 4, 6, 8 and 10
   rovers) was grouped under one `S8` row. The row showed "3 robots" while it
   also held a 10-robot timeout. `summarise` now groups by scenario and robot
   count, so the rows are `S8-3` ... `S8-10`.
2. **The fallback gave up on a start-tick deadlock.** At 8 and 10 rovers a
   later rover's only exit was used by an earlier rover at the same tick, so
   no amount of waiting could help and the batch became `TIMEOUT`. The
   fallback now:
   - retries the blocked rover with +200, +600 and +1400 extra ticks of
     horizon;
   - promotes the blocked rover to the front of the order and replans, up to
     `FALLBACK_REPAIR_ROUNDS = 6` times;
   - tries the shortest-first order once when promotion cannot help.

Observed on this machine: `S8-8` plans in about 1.1 s with CBS and no
fallback, and `S8-10` plans in about 1.8 s with CBS hitting the 3 000-node
limit and the repaired fallback producing a conflict-free plan. Both were
`TIMEOUT` or partly failed before the change. All scale runs are still
simulation-only (L2).

## 9. Settings, replan policy and re-allocation

One file holds every value that waits on Team A:
`config/team_b_settings.json`. Each block names its input ID. A test compares
the map block with `planning/maps.py` and the allocation block with
`planning/allocation.py`, so an edit that disagrees with the code fails with a
short message. `planning/settings.py` loads and validates the file and raises a
clear error for a missing file, bad JSON, a missing block or an out-of-range
number.

`planning/replanning.py` holds the replan policy: stale pose, 40 blocked ticks,
fault, new task, operator request or failed plan. Two replans are at least
20 ticks apart, except after a fault. A failed plan is retried at most twice.
The values are in the settings file.

`planning/allocation.reallocation_moves` holds the re-allocation rule: only a
rover fault moves a task, a task moves at most twice, and a task that finds no
safe free rover is reported. The dashboard does not yet call it on a live
fault; that needs the execution manager link.

Task completion uses a second rule,
`planning/allocation.recompute_on_completion`. On each replan the dashboard
offers every unfinished task, keeps each task with its present owner and gives
new work only to a free rover. So the rover that finishes a task takes the
waiting task, and no busy rover loses its task. `OperatorWorld.step` runs this
recompute at once when a task completes while another task waits.

## 10. Dashboard log and access (section 5.5)

- `/api/log.csv` saves the event feed, `/api/tasks.csv` saves the task table and
  `/api/log.json` saves the full state. The page has a "Save log" link.
- `/api/config` states the role, the rights and whether a token is needed.
- If `ANTS_DASHBOARD_TOKEN` is set, task and replan requests need the
  `X-ANTS-Token` header and the WebSocket needs `?token=`. Reads stay open on
  the local network. With the variable unset, the dashboard behaves as before.
- The live rover feed is **not** connected: the pose message is still missing
  from Team A (input A-5.5-1). The dashboard shows simulated motion.
- There are no frontend automated tests and no deployment yet.

## 11. Known limitations

- Map geometry is a documented rebuild. Both teams must confirm cell pitch,
  arena size, station cells and world-frame axes before integration.
- Battery and priority terms use stated defaults, not measured values. The
  battery drain rate, reserve, low limit, charger node and priority range need
  Team A's confirmation.
- The 10-rover S8 case needs the repaired fallback. It is a planning result
  only; 10 rovers in this arena is not a validated fleet size.
- The arena has no physical passing bays. S1 passes by using the cross-aisle
  loop, not by a widening, so a width-aware bay model is still missing.
- Corridor conflicts are reported, not resolved by CBS. The execution manager
  owns zone reservations.
- Mock rover motion in the dashboard is simulated. No UDP path is used there.
- The dashboard is a viewer. It never sends wheel commands.
- The dashboard has no live rover feed, no frontend automated tests and no
  deployment. The log is in memory; a restart clears it.
- The fault re-allocation function is tested but not wired to a live fault.
  The completion recompute is wired in `OperatorWorld`.
