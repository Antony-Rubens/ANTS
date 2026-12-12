# Audit: sections 4 and 5 against the project plan

Date: 12 December 2026. Checked by: Team B.

This page checks the plan document `ANTS_Final_Project_Status_and_Remaining_Work`
against the repository. It does not change the plan; it records what is done,
where the evidence is, and what is still open.

## Branches used for the audit

| Ref | Commit | What it holds |
| --- | --- | --- |
| `origin/team-b` | `49aa0fc` | Planner, dashboard and HIL baseline. 203 tests pass. |
| `feature/section-4-software` | `a5ec530` | All section 4 software: perception, execution, live UDP, planner join, zones, API token. 344 tests pass. |
| `feature/team-b-planner-comparison` | pushed | The 5.4 four-planner comparison and its report. Not merged. |
| `feature/team-b-section-5-tests` | pushed | Completion recompute, conflict-replan test, dashboard wiring. Not merged. |

**Important:** `origin/team-b` does not contain `perception/` or `execution/`.
Section 4 software is only on `feature/section-4-software`. The section 5
extras are only on their two branches. The team-b branch alone does not meet
sections 4.3 and 4.4 of the plan.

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
| Intrinsic calibration record | Open | Needs the camera; no calibration tool yet |
| One world frame, metres and radians | Done | `perception/frames.py` |
| Homography tested against four known points | Done | `perception/geometry.py`, tests |
| Calibrate at marker height | Open | Needs the mounted camera |
| DICT_4X4_50 and stable ID map | Done | `perception/aruco.py`, `id_to_robot` map |
| About 6 pixels per module | Open | Synthetic run gave 3.3 px/module; real optics must be chosen |
| Pose from centre and four corners, axle offset | Done | `marker_pose_from_corners`, `rover_pose_from_marker` |
| Pose message with all fields and validity words | Done | `perception/poses.py` |
| Missing, duplicate, jump, ambiguous heading, stale | Done | Detector rejects, `PoseTracker`, `jump_limit_m` = speed × interval × margin |
| Latency with 200 samples, 1/2/3 markers, median/p95/p99 | Partial | Harness and 200 synthetic frames done for 1, 2 and 3 markers; no real camera or real frame grab |
| Pose-age thresholds after measurement, with hysteresis | Partial | Thresholds exist with hysteresis but come from design values, not a real measurement |

### 4.4 Python protocol, execution manager and integration

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Joint review of the UDP v1 field table | Open | `docs/SIGNOFF_CHECKLIST.md`; needs Team A review |
| Freeze after vectors pass in Python and on ESP32 | Partial | Python passes C1-C4, T1, X1; ESP32 half needs hardware |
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

All items below are checked on `origin/team-b` (`49aa0fc`, 203 tests pass) and
`planning/verify_maps.py` prints: 75 grid nodes, 27 topometric nodes, 32 edges,
9 stations, 12 intersections, edge ticks 20/40/60/80, dwell 1 tick, 100 ms tick,
20 ticks per metre.

### 5.1 Existing map and planner verification

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Re-run tests, record command, commit, count, runtime | Done | `docs/TEAM_B_VERIFICATION.md`, 203 tests on `49aa0fc` |
| Verify 27/32 topometric and 75 grid from 11×17 | Done | `planning/verify_maps.py`, `test_maps.py` |
| Label Hungarian, ST-A*, CBS, prioritised, conflict checker, viewer | Done | `docs/TEAM_B_SECTION_5_REPORT.md`; the viewer is the dashboard arena view |
| Edge tick semantics, not one node per tick | Done | Edge weights 20/40/60/80; verifier prints `one node per tick: False` |
| Conflict counting: vertex, edge, corridor, parked | Done | `planning/conflicts.py`; five tests in `test_planning.py` |

### 5.2 Hungarian task allocation

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| SciPy `linear_sum_assignment`, cost = Dijkstra plus dwell in ticks | Done | `planning/allocation.py` |
| Do not describe battery-aware allocation as implemented | At risk | The code adds battery and priority terms with stated defaults, because Team A inputs are missing. The docstring and report call them defaults, but the allocation is battery-aware in effect. Team A must replace the defaults or the terms must be removed. |
| Document inputs, infeasible pairs, outputs and reasons | Done | `AllocationResult`, `as_dict`, report |
| Recompute on completion or unavailability without churn | Done on branch | `feature/team-b-section-5-tests`, `recompute_on_completion`; not on `team-b` |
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
| Compare independent A*, prioritised, grid-CBS, topometric CBS | Not merged | Exists on `feature/team-b-planner-comparison` with `planning/comparison.py` and `docs/TEAM_B_PLANNER_COMPARISON.md` |

### 5.5 Frontend and Digital Twin

| Plan item | Status | Evidence or gap |
| --- | --- | --- |
| Arena view: map, nodes, edges, stations, corridors, obstacles | Done | `frontend/src/App.jsx` |
| Rover ID, heading, pose, status colour | Done | Same file |
| Stale or invalid localization shown, not hidden | Done | Hatched marker and label for STALE and INVALID |
| Task queue and lifecycle | Done | Task table with state |
| Hungarian cost and reason at a useful level | Partial | Task shows robot and plan, not cost or reason |
| Plans with active and superseded, plan_id and map_version | Done | Plan list and path styling |
| Zone reservations with owner and waiting rover | Done | Reservation list and `waits <robot>` |
| Operator overview: state, battery, fault, telemetry time, pose age, comms, planner, safety | Partial | Battery, pose age and planner status shown; fault flags and safety state not rendered |
| Operator actions: task, hold, resume, replan, clear fault, ESTOP | Partial | Task and replan exist. Hold, resume, clear fault and ESTOP wait for the execution manager, which is on the unmerged section 4 branch |
| WebSockets for state, HTTP for actions, no wheel commands | Done | `/ws`, `/api/tasks`, `/api/replan`; `controls_wheels: false` |
| Session logging and optional replay view | Partial | CSV and JSON logs and a log view; no replay view |
| Keep it minimal, no auth roles, no cloud | Mostly | No roles and no cloud; an optional single token was added, which is not in the plan |

## Gaps to close before the PR

1. Merge `feature/section-4-software` into `team-b`. Without it the branch has
   no section 4 software at all.
2. Merge the two section 5 branches so 5.2 completion recompute and the 5.4
   four-planner comparison are on `team-b`.
3. Decide the battery and priority terms in allocation: keep them labelled as
   defaults, or remove them until Team A answers.
4. Add fault flags and safety state to the operator overview.
5. Add allocation cost and reason to the task table.
6. Add hold, resume, clear-fault and ESTOP buttons after the execution manager
   is merged.
7. Sign the packet layout and the zone list on `docs/SIGNOFF_CHECKLIST.md`.
8. Close the camera and hardware items only with real measurements.
