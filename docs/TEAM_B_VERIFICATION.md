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

`C(i, j) = Dijkstra travel time (start -> pickup) + Dijkstra travel time
(pickup -> drop-off) + 1 dwell tick`, in ticks. The tests compare the
Hungarian result against brute-force optimal assignments on random 3 x 3
instances. Battery-aware cost is not implemented and is not claimed.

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

## 8. Known limitations

- Map geometry is a documented rebuild. Both teams must confirm cell pitch,
  arena size, station cells and world-frame axes before integration.
- The arena has no physical passing bays. S1 passes by using the cross-aisle
  loop, not by a widening, so a width-aware bay model is still missing.
- Corridor conflicts are reported, not resolved by CBS. The execution manager
  owns zone reservations.
- Mock rover motion in the dashboard is simulated. No UDP path is used there.
- The dashboard is a viewer. It never sends wheel commands.
