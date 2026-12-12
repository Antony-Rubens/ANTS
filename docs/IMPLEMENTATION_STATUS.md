# ANTS implementation status

## Milestone 2: UDP/HIL software demonstration

- [x] Preserve the candidate fixed-point 28-byte packet codec.
- [x] Register telemetry endpoints independently by rover ID; expire each route after three seconds of monotonic time.
- [x] Provide an opt-in UDP/HIL runner; normal backend startup is unchanged.
- [x] Use one shared HIL UDP socket for both rover IDs, with independent rover state and 100 ms telemetry schedules.
- [x] Send VEL immediately and refresh it every 200 ms while requested.
- [x] Serialize refresh sends with STOP, DISARM, ESTOP, and ESTOP_RESET per rover.
- [x] Stop mock motion and enter WATCHDOG after one second without a command.
- [x] Keep the demo watchdog separate from `lease_ms`.
- [x] Keep interactive output quiet during telemetry and shut down on quit or Ctrl+C.

## Section 4 software (perception and execution)

- [x] One world frame, homography from four point pairs, marker pose and marker-to-axle offset.
- [x] ArUco `DICT_4X4_50` read-out with rejects for an unknown ID, a second marker and a bad size.
- [x] Pose message with validity words, jump limit from speed and frame interval, and hysteresis.
- [x] Latency report with median, p95 and p99 and a 200-sample warning.
- [x] Command authority: boot identity, sequence freshness with rollover, velocity limits, 150 ms lease, 300 ms watchdog, latched ESTOP.
- [x] Supervisory states DISARMED, IDLE, READY, RUNNING, HOLDING, FAULT and E_STOP_LATCHED with ESP32 mapping.
- [x] Exclusive zone reservations with direction locks, clearance release and fault hold.
- [x] Wait-for graph with cycle and prolonged-wait findings.
- [x] FastAPI status/control endpoints and a CLI status snapshot.
- [x] Three mock rovers in HIL, boot identities, reboot without motion and JSONL pose replay.
- [x] Frozen Python vectors C1-C4, T1 and X1 for the candidate packet layout.
- [x] Bridge from telemetry boot identity and supervisor commands to ARM/VEL/STOP/DISARM/ESTOP packets.
- [x] Live supervised path over UDP: `python -m execution.service --hil`, with command authority enforced in the mock rovers.
- [x] Camera pose source in the live loop: `--camera` and `--homography` publish poses through the pose tracker.
- [x] The interactive demo runs through the execution manager and the bridge, with the same authority rules.
- [x] The demo takes poses from the same camera or frame folder as the live stack; there is no fixed bench pose.
- [x] The bridge re-arms a rover after a disarm or an ESTOP reset, so a later move works.
- [x] Recorded-frame replay (`--frames <folder>`) for the camera path without a camera.
- [x] Planner-to-execution join: a space-time A* route runs through the manager to a mock rover at the goal.
- [x] Zone list in `config/arena_zones.json`, loaded with `--zones`, with a sign-off sheet.
- [x] Optional bearer token on every execution API route.
- [x] Mock rover and manager share one speed limit, so a legal command is not rejected as out of range.
- [x] Perception latency harness on synthetic frames, 200 samples per case.

Evidence: 344 tests pass on the section 4 branch. All of it is L2 or L3
simulation. The camera, ESP32 firmware, wiring, motors and physical safety
tests are not done. Synthetic latency: median 1.34 ms (1 marker) and 1.73 ms
(3 markers) on this laptop; this is not camera latency.

## Limitations

- These behaviors are implemented and exercised in Python tests. They do not establish ESP32 interoperability or physical safety.
- The packet codec remains a candidate. Session establishment, acknowledgements, sequence freshness, and firmware interoperability are unresolved.
- CRC32 detects accidental corruption and is not authentication.
- The one-second mock timeout and three-second endpoint expiry are demonstration settings, not validated firmware safety constants.
- No ESP32 firmware, physical hardware, wiring validation, or hardware testing is included or claimed.
