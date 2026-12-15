# Team A — section 4 software status

Status date: 12 December 2026
Branch: `feature/section-4-software`
Scope: the software parts of section 4 only.

The plan splits section 4 into five parts. Three need the rover or the camera
in the arena. This record says what was built, what was left out and why, so no
one reads a design as a test.

| Part | Status | Why |
| --- | --- | --- |
| 4.1 Hardware inventory and electrical validation | Not started | Needs the parts and a bench supply |
| 4.2 ESP32 firmware and physical rover | Not started | Needs the boards, motors and encoders |
| 4.3 Camera calibration and ArUco localization | Software done, camera work open | Camera model, mount, lens and arena calibration need the hardware |
| 4.4 Protocol, execution manager and integration | Software done | Runs in Python and in HIL simulation |
| 4.5 Physical safety and acceptance tests | Not started | Needs the physical rover |

## 4.3 What runs now

- `perception/frames.py` states one world frame: origin at an arena corner,
  +X along the 17-cell long side, +Y along the 11-cell short side, +theta
  counter-clockwise from +X, metres and radians. It also holds the marker size,
  the marker-to-rover offset, the camera frame interval and the jump-limit
  rule.
- `perception/geometry.py` fits a homography from at least four point pairs
  with Hartley normalisation, reports the reprojection error, and turns four
  marker corners into a marker pose. It moves that pose back to the wheel-axle
  midpoint with the marker offset. A marker whose measured size is far from
  the agreed size is rejected.
- `perception/aruco.py` reads `DICT_4X4_50` markers with OpenCV, maps marker
  IDs to robot IDs, and rejects an unknown ID, a second marker for one robot,
  a bad size or an ambiguous heading. OpenCV is optional: the geometry runs
  without it.
- `perception/poses.py` publishes a pose with robot_id, x_m, y_m, theta_rad,
  host acquisition time, frame sequence, validity and confidence. A missing
  marker ages the pose to DEGRADED and then STALE. Hysteresis stops flicker.
  A jump larger than maximum speed x frame interval x margin is marked INVALID
  with a reason.
- `perception/latency.py` reports median, p95 and p99 and says plainly when
  there are fewer than 200 samples, so no threshold is set from a short run.

`perception/benchmark.py` times detect-and-pose on synthetic frames and prints
median, p95 and p99. Run: `python -m perception.benchmark --frames 200
--markers 1`. The recorded run on this laptop (200 frames per case):

| Case | Median | p95 | p99 | Max position error |
| --- | --- | --- | --- | --- |
| 1 marker | 1.341 ms | 1.589 ms | 1.858 ms | 1.7 mm |
| 2 markers | 1.416 ms | 1.712 ms | 1.949 ms | 1.8 mm |
| 3 markers | 1.734 ms | 2.408 ms | 2.474 ms | 1.8 mm |

The synthetic marker was 20 px wide, which is 3.3 px per module. The plan asks
for about 6 px per module, so the real marker size and camera view must be
chosen to reach 6. These numbers are compute time on this laptop. They say
nothing about the camera, the lens, the frame grab or the arena.

Evidence: `perception/tests` has 24 tests. The ArUco tests render a synthetic
frame, detect the marker and recover the world pose to within 1 cm and 0.05 rad
on this machine (L2, simulation only). Nothing here measured the real camera,
the real lens, the real marker sheet or the real latency.

## 4.4 What runs now

- `execution/authority.py` holds one rover's command authority. It rejects an
  unknown boot identity, a duplicate or stale sequence, a velocity outside the
  limits and a command that arrives before ARM. Only an accepted packet
  refreshes the 150 ms lease and the 300 ms watchdog. ESTOP latches and works
  even with an old sequence. The values are provisional.
- `execution/supervisor.py` holds DISARMED, IDLE, READY, RUNNING, HOLDING,
  FAULT and E_STOP_LATCHED, with a mapping to the ESP32 states. A plan runs only
  when it is SUCCESS, for this robot, on this map version, with ordered finite
  waypoints. A stale or invalid pose holds the rover and stops commands. A new
  boot identity drops the plan and needs a new pose, arm and replan. The wheel
  loop stays on the ESP32; this layer sends a chassis command only.
- `execution/reservations.py` runs the zone flow FREE, REQUESTED, GRANTED,
  OCCUPIED, RELEASING, FREE. Zones are exclusive, a corridor has a direction
  lock, release needs three consecutive valid frames with no footprint inside,
  and an invalid frame restarts the count. A faulted rover keeps its zone until
  an operator clears the fault.
- `execution/waits.py` builds the wait-for graph. A cycle, or a long wait behind
  a stationary blocker, asks for a hold and a replan. A long wait behind a
  moving blocker only says to keep waiting, because a timeout alone is not
  proof of deadlock.
- `execution/manager.py` puts supervisors, zones and waits under one lock, and
  turns a Team B plan dict plus a Team A pose into a chassis command.
- `execution/service.py` gives thin FastAPI status and control endpoints
  (status, one rover, zones, waits, hold, resume, clear fault, ESTOP and ESTOP
  reset) and a CLI: `python -m execution.service --status` prints one snapshot,
  `--serve` starts the app on 127.0.0.1:8010.
- `hil/replay.py` replays a JSONL pose capture into the execution manager.
- `hil/udp_runner.py` now starts three mock rovers by default and accepts any
  unique robot ID list. Telemetry carries the boot identity. `MockRover.reboot`
  gives a new boot ID, zero velocity and UNARMED, and never resumes motion.
- `backend/app/demo_runner.py` drives the demo through the same execution
  manager and bridge, so one set of rules covers the demo and the supervised
  stack. It takes poses from the same camera or frame folder as the live stack
  (`--camera` or `--frames` with `--homography`), and it refuses to move without
  a pose source. The one demo concession is that the bench arms the rovers once
  at start, because an operator jogs them without a planner. `set_pose` is for
  a quick single-pose check only.

- `execution/bridge.py` joins the packet path to the manager. Telemetry sets
the boot identity, a new identity forces DISARMED and a new pose, arm and plan.
Each tick the bridge sends ARM once when a rover starts running, one VEL packet
while it runs, a STOP when it must hold, DISARM when it is disarmed and a
latched ESTOP when the operator latches one. After a DISARM or an ESTOP reset
the chassis is unarmed again, so the bridge arms it before the next VEL.
- `execution/live.py` runs that bridge over a real UDP socket against the three
mock rovers. `python -m execution.service --hil` starts it, and `--serve` adds
the API. The mock rovers check every command with `CommandAuthority` on the
receiving side, so an unknown boot identity, a duplicate sequence or an expired
lease cannot move a rover. A rover whose lease runs out stops by itself.
  Run: `python -m execution.service --hil --seconds 1`.
- `perception/camera_source.py` turns one frame into manager poses: ArUco
  detection, the pose tracker, then `update_pose` for every robot. A marker that
  is not in the frame ages its pose instead of showing an old position. The
  frame source is a camera or any object with `read()`. The live loop reads the
  camera and publishes the poses, so the pose does not come from the API.
  Enable it with `python -m execution.service --hil --camera 0 --homography
  config/arena_homography.json`. The file holds `image_points`, `world_points`
  and `markers` (marker ID to robot ID). The same record works for recorded
  frames and for a real camera.
- `perception/frame_replay.py` reads recorded frames from a folder in name order
  and loops, so the camera path runs without a camera. Use `--frames <folder>`
  with the same calibration record. One frame is read per tick.
- `execution/planner.py` runs the Team B space-time A* for one task and returns
  an execution plan dict with world waypoints and planned ticks. The end-to-end
test takes that plan through the manager and the live loop to a mock rover at
  the goal node, so planning and execution now share one clock and one plan.
- `execution/zone_config.py` loads and saves the zone list as JSON, with
  map version, status, who agreed and notes. The proposed list is
  `config/arena_zones.json`. `--zones` selects another file at run time.
- `execution/service.py` has an optional bearer token (`--token` or
  `ANTS_API_TOKEN`) on every route. Without a token the API stays open for
  local use.
- `protocol/vectors.py` freezes the public vectors C1-C4, T1 and X1 as hex. Any
change to the field order, byte order, magic, version, command or state breaks
the test on purpose. Python passes all six. The same vectors are still to be
tried on the ESP32.

Evidence: `execution/tests` and `backend/tests/test_section4_hil.py` cover the
lease, sequence rollover, boot change, ESTOP latch, plan validation, hold on a
stale pose, route replacement, fault and recovery, zone contention, direction
lock, clearance release, wait cycles, the endpoints, the CLI, telemetry to
chassis-command bridging, three mock rovers, pose replay, camera frames that
become manager poses, a live session that moves, holds, stops and reboots a
mock rover over UDP, and the demo runner on the same manager and bridge. All of
this is L2 (simulation) or L3 (mock rovers over the real packet path), never L4.

## Still open in section 4.4

- The UDP packet layout, the lease and the watchdog stay provisional until the
  Python and ESP32 test vectors agree. The Python half of C1-C4, T1 and X1 now
  passes; the ESP32 half needs the boards and the firmware.
- The plan-to-command link is tested with synthetic plans and synthetic frames.
  It has not run with a live planner and the real camera on the same clock, and
  the real homography record still needs the mount and the calibration run.
- The zone list is a proposed list on `ants-arena-v1`; Team B and Team A must
  agree the real zones, holding points and direction locks. The review and
  sign-off steps are in `docs/SIGNOFF_CHECKLIST.md`.
- The packet layout stays proposed until the same review sheet is signed and
  the ESP32 passes the vectors. `docs/SIGNOFF_CHECKLIST.md` lists the open
  questions (lease, watchdog, state numbers, robot IDs).
- The API has no authentication; keep it on the local network.
