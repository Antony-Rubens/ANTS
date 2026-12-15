# Team B — inputs needed from Team A (section 5, 5.1–5.5)

Status date: 15 December 2026
Owner: Team B (mancity142)
Basis: `team-b` plus `feature/section-5-5-closure`; 390 tests pass; frontend build passes.

Every item has an ID. Team A can answer each ID in the "Answer" line and add a
link or file. Team B marks an item **closed** only when the evidence is in the
repository or linked from it.

How to answer:

| Field | Meaning |
| --- | --- |
| Answer | the value, decision or "no" |
| Owner | one named person in Team A |
| Date | date of the answer |
| Evidence | file, commit, drawing, capture or message link |

---

## 0. Priority list (answer these first)

These six items block the most work. Without them the rest cannot be closed.

| # | Item | Blocks |
| --- | --- | --- |
| P1 | A-5.1-1 map sign-off (size, pitch, origin, axes) | 5.1, 5.3, 5.5 |
| P2 | A-5.1-3 station list and node IDs | 5.1, 5.2, 5.5 |
| P3 | A-5.3-1 horizon and A-5.3-2 CBS/fallback approval | 5.3, 5.4 |
| P4 | A-5.2-1 battery model and A-5.2-2 priority rules | 5.2 |
| P5 | A-5.4-1 original scenario set and 38/48 + 2.3x source data | 5.4 |
| P6 | A-5.5-1 live telemetry spec, port, sample capture | 5.5 |

---

## 5.1 Map and conflict model

Team B rebuilt the map as `planning/maps.py` (`ants-arena-v1`) because no map
code is in `main` or `team-b`. These answers turn the rebuild into an agreed
map.

### A-5.1-1 — Arena geometry sign-off
Question: Is the arena 1.65 m x 2.55 m (about 1.7 m x 2.5 m) with a 0.15 m
cell pitch, and is the origin at a corner with +X along the 11-cell (1.65 m)
side and +Y along the 17-cell (2.55 m) side?
Note: the code now uses the Zeroth review proposal of 0.15 m cells and
0.25 m/s. Confirm the measured arena size and cell pitch.
Also: what is the allowed error in metres for each measured dimension?
Why: every node coordinate, edge length and tick cost depends on this.
Answer:
Owner: Date: Evidence:

### A-5.1-2 — Walkable cell layout
Question: Confirm three vertical aisles at cell x = 1, 5, 9 (full 17 cells)
and four cross aisles at cell y = 1, 5, 9, 13 (x = 1..9), which gives 75 free
cells out of 187. At 0.15 m per cell the aisles are at 0.15 m, 0.75 m and
1.35 m across a 1.65 m width. Are there any other free cells, doors, gaps or
blocked cells?
Why: 75 grid nodes and 112 obstacles are asserted by the tests.
Answer:
Owner: Date: Evidence:

### A-5.1-3 — Station list and node IDs
Question: Give the nine station cells with their physical names and their
pickup and drop-off node IDs. State the approach side for each station (which
aisle the rover comes from).
Team B currently uses: (1,2) (1,6) (1,11) (5,3) (5,7) (5,15) (9,4) (9,10) (9,14).
Why: tasks, allocation cost and the dashboard use these IDs.
Answer:
Owner: Date: Evidence:

### A-5.1-4 — Authoritative topometric map
Question: Does Team A hold a topometric map file (27 nodes, 32 edges)? If yes,
send it (JSON, CSV or drawing) and its version string. If no, accept Team B's
rebuilt 27/32 graph as the shared map.
Why: two different maps cannot be merged at integration.
Answer:
Owner: Date: Evidence:

### A-5.1-5 — Tick and speed constants
Question: Confirm tick = 100 ms, rover speed = 0.25 m/s, so 1 m = 40 ticks and
one 0.15 m cell = 6 ticks. The control path and planner now both use 0.25 m/s.
Confirm the speed, edge time = cells x 6 ticks, DWELL = 1 tick, and that one
node is **not** one tick. If a rover's real speed differs, give the measured
value per rover.
Why: edge weights, horizon and makespan estimates all use these numbers.
Answer:
Owner: Date: Evidence:

### A-5.1-6 — Zone and conflict ownership
Question: Confirm the zone set (corridor, intersection, station) and the
exclusive zone rules. State who owns zone reservations at runtime: Team A's
execution manager, or Team B's planner?
Team B currently reports corridor conflicts but does not resolve them; CBS
resolves only vertex and edge conflicts.
Why: this decides which layer must be changed before integration.
Answer:
Owner: Date: Evidence:

### A-5.1-7 — Physical survey data
Question: Send the measured arena data: wall positions, aisle widths, station
marker IDs (ArUco, AprilTag or reflector), any obstacle that is fixed, and the
odometry calibration for each rover. State the measurement method and date.
Why: section 5.1 needs a map that matches the room, not a drawing.
Answer:
Owner: Date: Evidence:

### A-5.1-8 — Map sign-off statement
Question: Give a one-line sign-off: "Map `ants-arena-v1` is approved by Team A
on <date>" or list the changes needed. This line goes into the section 5 report.
Answer:
Owner: Date: Evidence:

---

## 5.2 Task allocation

The allocator cost is the plan cost only: travel to the pickup, then to the
drop-off, plus one dwell tick, in ticks. There is no battery term and no
priority term. These answers add one only if Team A asks for it.

### A-5.2-1 — Battery model
Question: Give the battery scale and unit (percent or volts), the low and
critical thresholds, the consumption model (per metre, per tick or per task),
the reserve needed to return to a charger, and the charger node IDs.
Why: the cost is `travel to pickup + pickup to drop-off + 1 dwell tick`, in
ticks. It has no battery term until Team A answers.
Current cost: no battery term.
Answer:
Owner: Date: Evidence:

### A-5.2-2 — Priority rules
Question: Give the priority range, whether a high-priority task may pre-empt a
running task, the maximum wait allowed for a low-priority task, and whether
priority may break first-in-first-out order.
Why: the allocator takes a `priority` field but the cost ignores it.
Current cost: no priority term.
Answer:
Owner: Date: Evidence:

### A-5.2-3 — Re-allocation rules
Question: When may a task be moved to another rover? Allowed triggers (rover
fault, blocked over N ticks, new urgent task, battery drop), the maximum
re-plans per task, the anti-thrash rule, and who approves a move during the
demo.
Why: each replan currently makes a new `plan_id`.
Default in use: only a rover fault moves a task, a task moves at most twice,
and a task with no safe free rover is reported (`reallocation_moves`).
Answer:
Owner: Date: Evidence:

### A-5.2-4 — Task message format
Question: Give the task schema Team A will send: field names, ID format, are
pickup and drop-off node IDs or x/y coordinates, service time, deadline,
payload, cancel and update messages.
Why: the dashboard and `planning/allocation.py` must read the same fields.
Answer:
Owner: Date: Evidence:

### A-5.2-5 — Execution manager interface
Question: Name the owner of the execution manager. Give its API or message
schema for task accepted, rejected, started, progress, completed and failed,
and its status words.
Why: section 5.2 needs a hand-off point between allocator and execution.
Answer:
Owner: Date: Evidence:

### A-5.2-6 — Rover capability and fault data
Question: Which rovers can take which tasks? Give the fault flags, how a
faulted rover is removed from the pool, and the safe park node for each rover.
Why: benchmark S8 loses one run when rover `r7` cannot get a safe route.
Answer:
Owner: Date: Evidence:

---

## 5.3 Planning

### A-5.3-1 — A* horizon approval
Question: Do you accept an adaptive horizon of 3 x the free-space route + 200
ticks, with a minimum of 200 ticks? If not, give the required fixed horizon or
the worst-case route in metres.
Team B kept the adaptive horizon because a fixed 200-tick horizon covers about
5 m at 0.25 m/s and waiting for other rovers can exceed 200 ticks.
Why: the reported setting cannot be used as written.
Answer:
Owner: Date: Evidence:

### A-5.3-2 — CBS limit and fallback approval
Question: Is CBS with a 3 000-node limit plus prioritised fallback acceptable
for section 5.3? Or is a lower or higher limit required? Who signs off that a
fallback plan may be used in the demo?
Why: scenarios S3, S4 and S8 hit the node limit and use the fallback.
Answer:
Owner: Date: Evidence:

### A-5.3-3 — Replan triggers
Question: Give the triggers and limits for replanning: pose age, blocked for N
ticks, new task, fault, operator command. Give the minimum interval between
replans and the retry count for `NO_PATH` and `TIMEOUT`.
Why: the policy is implemented but its values are defaults.
Default in use: stale pose, 40 blocked ticks, fault, new task, operator
request or failed plan; 20 ticks between replans; 2 retries.
Answer:
Owner: Date: Evidence:

### A-5.3-4 — Robot shape and passing
Question: Give each rover's footprint length, width and radius, the safety
margin, and whether the rover can turn in place. State where two rovers can
pass in the arena.
Why: the map has no passing bay, so scenario S1 passes only by using the
cross-aisle loop.
Answer:
Owner: Date: Evidence:

### A-5.3-5 — Start poses and map version at runtime
Question: Who sends the real start pose and the map version for each rover, at
what rate, and in which frame? Give the node IDs used as home positions.
Why: plans must start from a valid pose on the same map version.
Answer:
Owner: Date: Evidence:

### A-5.3-6 — Clock and tick ownership
Question: Who is the time master? Do plans start at global tick or at 0? What
clock drift or offset is allowed between planner and rovers?
Why: a wrong tick base makes a conflict-free plan collide on the floor.
Answer:
Owner: Date: Evidence:

### A-5.3-7 — Plan hand-over format
Question: Does Team A accept the plan JSON Team B produces (`plan_id`,
`map_version`, `task_id`, `waypoints` with `node_id`, `x_m`, `y_m`,
`planned_tick`, status)? Give any extra fields the execution side needs, for
example speed, heading or stop flags.
Answer:
Owner: Date: Evidence:

---

## 5.4 Evaluation

### A-5.4-1 — Original scenario set and source data
Question: Send the original S1–S8 definitions (start poses, task lists, seeds)
and the raw data behind 38/48 = 79.2 % and the 2.3x speedup, with the method
used to measure them. If the data is lost, state that in writing.
Why: Team B rebuilt the scenarios; the two reported figures cannot be
reproduced or endorsed without the source.
Answer:
Owner: Date: Evidence:

### A-5.4-2 — Scenario set approval
Question: If the original set is lost, do you approve Team B's S1–S8
definitions in `planning/scenarios.py` as the section 5 evaluation set?
Answer:
Owner: Date: Evidence:

### A-5.4-3 — HIL benchmark plan
Question: Give the hardware and room, the date and time slot, the safety
officer and test lead, the rovers and batteries available, and the pass/fail
rule for each run. State how success, solve time and makespan are measured on
real hardware.
Why: section 5.4 needs at least one hardware run to reach L3. All current
results are software-only (L2).
Answer:
Owner: Date: Evidence:

### A-5.4-4 — Acceptance thresholds
Question: Give the numbers section 5 must meet: minimum success rate, maximum
p95 solve time, maximum makespan, and the baseline planner or version to
compare against.
Why: a result cannot be called a pass without a threshold.
Answer:
Owner: Date: Evidence:

### A-5.4-5 — Test case list for the demo
Question: Send the ordered list of demo cases Team A expects (scenario, robots,
tasks, expected result) and the time budget for the demo.
Answer:
Owner: Date: Evidence:

---

## 5.5 Digital Twin dashboard

### A-5.5-1 — Live telemetry feed
Question: Give the UDP or WebSocket source for live data: protocol and version,
packet size, IP and port, send rate, field list and units (x, y, theta, tick,
battery, fault flags, pose quality, `plan_id`, `map_version`). Send one sample
capture file (pcap or hex dump) and the decoder you use.
Why: the dashboard now receives the 28-byte telemetry packet on UDP 5005, but
the packet has no x, y or theta. A live pose source and one sample capture are
still needed.
Answer:
Owner: Date: Evidence:

### A-5.5-2 — Pose and quality rules
Question: Confirm the pose quality words and thresholds. Team B uses VALID
under 0.7 s, DEGRADED under 1.5 s, STALE at 1.5 s and more. Confirm the frame
the dashboard must draw in.
Why: a stale pose must never be drawn as the current position.
Answer:
Owner: Date: Evidence:

### A-5.5-3 — Access and deployment
Question: Who will use the dashboard (names, roles), does it need a login, and
where must it run (which laptop or edge server, which port, which network)?
Give the browser to support for the demo.
Why: sections 5.5 and the report need an access rule and a host.
Answer:
Owner: Date: Evidence:

### A-5.5-4 — Dashboard write rights
Question: May the dashboard send tasks and replan commands to the real
execution manager, or must it be read-only in the final demo? If it may write,
give the endpoint and its authentication.
Why: the dashboard is a viewer now and never sends wheel commands.
Answer:
Owner: Date: Evidence:

### A-5.5-5 — Log and evidence retention
Question: What must be logged, for how long, in which format (CSV, JSON,
video), and who keeps the copy for the report?
Default in use: events as CSV, tasks as CSV and the full state as JSON, kept in
memory until restart, downloaded from the dashboard.
Answer:
Owner: Date: Evidence:

### A-5.5-6 — Integration session
Question: Give the date, time, place and owner of the first integration
session, the branch or commit to use, the Python and Node versions, and the
ports to open. Confirm one named contact from each team.
Why: live feed, map version and task format must be tested together once.
Answer:
Owner: Date: Evidence:

---

## Cross-cutting questions

### A-X-1 — Decision owner
Question: Who in Team A can approve map, horizon, CBS limit, scenario set and
access items? Give one name and a reply deadline.
Answer:
Owner: Date: Evidence:

### A-X-2 — Reply format
Question: Will Team A answer in this file, or send answers in another file?
Team B will add the answers to this file and mark each item closed.
Answer:
Owner: Date: Evidence:

### A-X-3 — Section 5 report split
Question: Which parts of the section 5 report does Team A write? Team B has the
5.1–5.5 evidence but has not written report text yet.
Answer:
Owner: Date: Evidence:

### A-X-4 — Safety rules for HIL
Question: Give the safety rules for a hardware run: who may press emergency
stop, the exclusion zone, the maximum speed, and the stop procedure.
Answer:
Owner: Date: Evidence:

---

## What Team B does with each answer

| Answer | Team B action |
| --- | --- |
| Map geometry differs | Update `planning/maps.py`, re-run `verify_maps`, retest |
| Station IDs differ | Update `STATION_CELLS`, dashboard seed tasks, retest |
| Battery model given | Add the battery term to `task_cost` and its tests |
| Priority rules given | Add the priority term and pre-emption rule to allocation |
| Re-allocation rules given | Add re-allocation path to `planning/allocation.py` and dashboard replan |
| Horizon approved | Record as agreed setting; remove the "deviation" note for that row |
| CBS limit changed | Change `CBS_NODE_LIMIT` and rerun the benchmark |
| Scenario data received | Re-run S1–S8 with the original seeds and compare |
| HIL slot received | Run the hardware benchmark and add L3 evidence |
| Live pose source received | Add a pose decoder to `backend/app/operator_world.py` |
| Access rule received | Add login or state "read-only, LAN only" in the report |
| Thresholds received | Mark each result pass or fail in the report |

---

## Copy-paste message to Team A

> Hello Team A,
>
> Team B needs a few inputs to close section 5 (5.1 to 5.5). The full list with
> IDs is in `docs/TEAM_B_INPUTS_FROM_TEAM_A.md` on branch `team-b`.
>
> Please answer the six priority items first:
> P1 map sign-off (size, cell pitch, origin, axes), P2 station cells and node
> IDs, P3 A* horizon and CBS/fallback approval, P4 battery and priority rules,
> P5 original S1–S8 data and the 38/48 and 2.3x source, P6 live telemetry spec
> with one sample capture.
>
> For each item, please give the answer, one owner name, the date and a link to
> the evidence. A short reply in the file is enough.
>
> These answers are the input for our next stage: map agreement, battery and
> priority cost, re-allocation, hardware benchmark and dashboard live pose source.
>
> Thanks,
> Team B
