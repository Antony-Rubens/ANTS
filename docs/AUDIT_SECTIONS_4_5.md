# Audit: sections 4 and 5 against the project plan

Date: 15 December 2026. Checked by: Team B. A row-by-row map to both review documents is in `docs/DOCUMENT_ALIGNMENT.md`.

This page checks the plan document `ANTS_Final_Project_Status_and_Remaining_Work`
against the repository. It does not change the plan; it records what is done,
where the evidence is, and what is still open.

## Branches used for the audit

| Ref | Commit | What it holds |
| --- | --- | --- |
| `origin/team-b` | `e44e80f` | Merged baseline: planner, dashboard, section 4 software, planner comparison, allocation cost fix, dashboard columns. 353 tests pass. |
| `feature/section-5-5-closure` | this branch | Replay view, calibration and optics tools, firmware vector header, exact allocation cost, dashboard views and review alignment. 390 tests pass and the frontend build passes. |

`origin/team-b` now contains `perception/`, `execution/`, `hil/`,
`planning/comparison.py` and the completion recompute. The earlier audit note
that section 4 software was only on a side branch no longer applies.

Earlier on this branch the test count was lower because the battery and
priority cost tests were removed together with those terms. The new tests for the replay view, calibration tool, optics check, firmware vector header and
review alignment bring the count to 385. No test was weakened or skipped.

## Section 4

### 4.1 Hardware inventory and electrical validation

Not started. Needs parts, a bench supply and a multimeter. The zone file and
the packet review are software; they do not replace this.

### 4.2 ESP32 firmware and physical rover

Not started. No firmware in the repository. The mock rover mirrors the boot
rules (boot UNARMED, new boot ID, no auto resume) but that is simulation only.

### 4.3 OpenCV, camera calibration and ArUco localization

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Camera inventory and 1280×720 against 1920×1080 | Open | Needs the camera |
| Rigid mount, locked focus and exposure, newest frame | Open | Needs the camera |
| Intrinsic calibration record | Software done; camera run open | `perception/calibrate.py` builds the matrix and distortion from chessboard images and writes the homography record; the real run needs the camera |
| One world frame, metres and radians | Done | `perception/frames.py` |
| Homography tested against four known points | Done | `perception/geometry.py`, tests |
| Calibrate at marker height | Open | Needs the mounted camera |
| DICT_4X4_50 and stable ID map | Done | `perception/aruco.py`, `id_to_robot` map |
| About 6 pixels per module | Software done; optics open | `perception/optics.py` computes pixels per module and the marker or sensor width needed for 6. The synthetic run gave 3.3 px/module, so real optics must be chosen |
| Pose from centre and four corners, axle offset | Done | `marker_pose_from_corners`, `rover_pose_from_marker` |
| Pose message with all fields and validity words | Done | `perception/poses.py` |
| Missing, duplicate, jump, ambiguous heading, stale | Done | Detector rejects, `PoseTracker`, `jump_limit_m` = speed × interval × margin |
| Latency with 200 samples, 1/2/3 markers, median/p95/p99 | Partial | Harness and 200 synthetic frames done for 1, 2 and 3 markers; no real camera or real frame grab |
| Pose-age thresholds after measurement, with hysteresis | Partial | Thresholds exist with hysteresis but come from design values, not a real measurement |

### 4.4 Python protocol, execution manager and integration

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Joint review of the UDP v1 field table | Open | `docs/SIGNOFF_CHECKLIST.md`; needs Team A review |
| Freeze after vectors pass in Python and on ESP32 | Partial | Python passes C1-C4, T1, X1; `protocol/firmware_vectors.py` writes the same six vectors to `rover/firmware/test_vectors.h`; ESP32 half needs hardware |
| One codec source of truth | Done | `protocol/packet.py`; no second codec |
| Malformed length, magic, version, CRC, robot, command, NaN, range, session, sequence, rollover | Done | `backend/tests/test_protocol.py`, `execution/tests/test_authority.py` |
| Rejected packets never refresh lease or grant motion | Done | `CommandAuthority`, tests |
| Boot ID change forces DISARMED and re-localise, re-arm, replan | Done | `Supervisor.new_session`, bridge, live and demo tests |
| Plans joined to timestamped poses; no partial or invalid plan | Done | `execution/planner.py`, `Supervisor` validation, end-to-end test |
| States DISARMED to E_STOP_LATCHED, mapped to ESP32 states | Done | `execution/supervisor.py`, `ESP32_STATE` |
| Zones FREE to FREE with footprint clearance | Done | `execution/reservations.py`, tests |
| Direction lock, safe hold points, fault keeps the zone | Done | Reservations tests |
| Wait-for cycles and stationary-blocker rule | Done | `execution/waits.py`, tests |
| Thin FastAPI and CLI; control never waits on the dashboard | Done | `execution/service.py`, tests |
| At least three mock rovers and pose replay | Done | `hil/udp_runner.py` (default three), `hil/replay.py` |
| Test command loss, delayed telemetry, stale pose, route replacement, zone contention, stall, reboot, recovery | Done | Command loss and lease in `test_live.py` and `test_authority.py`; late or older-boot telemetry ignored in `test_bridge.py`; the rest in `test_bridge.py`, `test_reservations.py`, `test_supervisor.py` |

### 4.5 Physical safety and acceptance tests

Not started. Every item needs the physical rover, the router and the bench.

## Section 5

Checked on `origin/team-b` (`e44e80f`) and this branch. The full suite passes:
`390 passed, 1 warning` (Starlette/httpx deprecation). The frontend build
passes. `python -m planning.verify_maps` prints: 75 grid nodes, 112 obstacles of
187, 27 topometric nodes, 32 edges, 9 stations, 12 intersections, edge ticks
6/12/18/24, one node per tick False, 100 ms tick, 0.15 m cells, 1.65 x 2.55 m
arena, 0.25 m/s, 6 ticks per cell, 40 ticks per metre, dwell 1.

### 5.1 Existing map and planner verification

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Re-run tests, record command, commit, count, runtime | Done | `docs/TEAM_B_VERIFICATION.md`; 390 tests on this branch |
| Verify 27/32 topometric and 75 grid from 11×17 | Done | `planning/verify_maps.py`, `test_maps.py` |
| Label Hungarian, ST-A*, CBS, prioritised, conflict checker, viewer | Done | `docs/TEAM_B_SECTION_5_REPORT.md`; the viewer is the dashboard arena view |
| Edge tick semantics, not one node per tick | Done | Edge weights 6/12/18/24; verifier prints `one node per tick: False` |
| Conflict counting: vertex, edge, corridor, parked | Done | `planning/conflicts.py`; five tests in `test_planning.py` |

### 5.2 Hungarian task allocation

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| SciPy `linear_sum_assignment`, cost = Dijkstra plus dwell in ticks | Done | `planning/allocation.py`: cost is travel to pickup + pickup to drop-off + dwell. No other term. |
| Do not describe battery-aware allocation as implemented | Done | The battery and priority terms were removed. `cost_breakdown` returns base, travel, cost and feasible only. A task keeps its `priority` value for the record but the cost ignores it. |
| Document inputs, infeasible pairs, outputs and reasons | Done | `AllocationResult`, `as_dict`, `REASON_COST`, report |
| Recompute on completion or unavailability without churn | Done | `recompute_on_completion`, dashboard replan, tests; merged on `team-b` |
| Brute-force check of the Hungarian result | Done | `test_allocation.py` |

### 5.3 Space-Time A*, CBS and prioritised planning

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| ST-A* over (node, tick) with waits | Done | `planning/st_a_star.py`, tests |
| CBS branches on the first conflict, two constraints, replan only affected rover | Done | `planning/cbs.py`, `test_cbs` cases in `test_planning.py` |
| Prioritised fallback is validated, never fabricated | Done | `prioritised_planning` validates routes; tests |
| Settings 3,000 nodes, 60 s, horizon 200, dwell 1 | Done with a note | `cbs.py`: node limit 3,000, offline limit 60 s, reported horizon 200, dwell 1. The horizon is length-aware, not fixed at 200; the docs state this. |
| Statuses SUCCESS, NO_PATH, TIMEOUT, INVALID_INPUT | Done | `planning/plans.py` |
| New plan_id per replan, full plan contract | Done | `Plan.__post_init__`, `test_replan_creates_a_new_plan_id` |

### 5.4 Dense scenarios and reproducible benchmarks

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| S1-S8 scenarios | Done | `planning/scenarios.py`; S3 has 3 rovers, the plan says 3-4 |
| 20 seeds and 5 repeats | Done | `run_benchmark(seeds=20, repeats=5)` |
| Success rate, p50/p95, expansions, conflicts, cost, makespan, timeouts, reasons | Done | `planning/benchmark.py` `summarise` |
| Wilson confidence intervals | Done | `wilson_interval` |
| Compare independent A*, prioritised, grid-CBS, topometric CBS | Done | `planning/comparison.py`, `docs/TEAM_B_PLANNER_COMPARISON.md`; merged on `team-b` |

### 5.5 Frontend and Digital Twin

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Arena view: map, nodes, edges, stations, corridors, obstacles | Done | `frontend/src/App.jsx` |
| Rover ID, heading, pose, status colour | Done | Same file |
| Stale or invalid localization shown, not hidden | Done | Hatched marker and label for STALE and INVALID |
| Task queue and lifecycle | Done | Task table with state |
| Hungarian cost and reason at a useful level | Done | Task table shows the cost in ticks, the cost terms in the reason, and the assignment trigger in its own column |
| Plans with active and superseded, plan_id and map_version | Done | Plan list and path styling |
| Zone reservations with owner and waiting rover | Done | Reservation list and `waits <robot>` |
| Operator overview: state, battery, fault, telemetry time, pose age, comms, planner, safety | Done | Rover table shows fault flags, safety state and last telemetry age |
| Operator actions: task, hold, resume, replan, clear fault, ESTOP | Done | `/api/rovers/{id}/hold`, `/resume`, `/clear-fault`, `/api/estop`, `/api/estop/reset`; buttons in the Actions panel. They act on the twin, not on wheel commands. |
| WebSockets for state, HTTP for actions, no wheel commands | Done | `/ws`, `/api/tasks`, `/api/replan` and the rover actions; `controls_wheels: false` |
| Session logging and optional replay view | Done | CSV and JSON logs and a log view; `/api/replay` and the Replay panel show rover tracks, frames and events |
| Keep it minimal, no auth roles, no cloud | Mostly | No roles and no cloud; an optional single token was added, which is not in the plan |

## Gaps that remain

1. Sign the packet layout and the zone list on `docs/SIGNOFF_CHECKLIST.md`.
2. Close the camera and hardware items only with real measurements.
3. Answer the allocation inputs A-5.2-1 and A-5.2-2 before a battery or priority
   term is added.
4. Confirm the live pose source when Team A sends its spec (A-5.5-1). The
   dashboard receives live UDP telemetry on port 5005, but the packet has no
   pose fields, so external live feeds show pose STALE.
5. Confirm the arena scale (1.65 x 2.55 m at 0.15 m cells), the 0.25 m/s
   speed limit and the UDP ports (5006 rover, 5005 laptop) from the Zeroth
   review. The code, tests and reports now use these proposal values; joint
   sign-off is still open (see `docs/SIGNOFF_CHECKLIST.md` section 3 and
   `docs/DOCUMENT_ALIGNMENT.md`).
