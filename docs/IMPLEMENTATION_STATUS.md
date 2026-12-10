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

## Limitations

- These behaviors are implemented and exercised in Python tests. They do not establish ESP32 interoperability or physical safety.
- The packet codec remains a candidate. Session establishment, acknowledgements, sequence freshness, and firmware interoperability are unresolved.
- CRC32 detects accidental corruption and is not authentication.
- The one-second mock timeout and three-second endpoint expiry are demonstration settings, not validated firmware safety constants.
- No ESP32 firmware, physical hardware, wiring validation, or hardware testing is included or claimed.
