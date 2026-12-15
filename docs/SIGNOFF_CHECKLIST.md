# Sign-off checklist for the shared section 4 items

Two decisions belong to Team A and Team B together. The code already runs on
the current answers, but the packet layout and the zone list stay marked as
proposed until this page is signed.

## 1. UDP v1 packet layout

Candidate layout: 28 bytes, little-endian, CRC32 over bytes 0 to 23.

| Offset | Size | Field | Command packet | Telemetry packet |
| --- | --- | --- | --- | --- |
| 0 | 1 | magic | `0xAA` | `0x55` |
| 1 | 1 | version | 1 | 1 |
| 2 | 1 | packet type | 1 | 2 |
| 3 | 1 | robot ID | 0-255 | 0-255 |
| 4 | 4 | session / boot ID | host-issued | rover boot ID |
| 8 | 4 | sequence | command counter | telemetry counter |
| 12 | 2 | velocity | mm/s, signed | mm/s, signed |
| 14 | 2 | angular velocity | mrad/s, signed | mrad/s, signed |
| 16 | 2 | battery | unused (0) | mV |
| 18 | 2 | lease | ms | unused (0) |
| 20 | 2 | fault flags | unused (0) | bits 11-15 reserved |
| 22 | 1 | command | 0-6 | 0 |
| 23 | 1 | rover state | 0 | 0-6 |
| 24 | 4 | CRC32 | bytes 0-23 | bytes 0-23 |

Rules the execution side already enforces:

- A packet from another boot identity never moves the rover.
- A duplicate or stale sequence never refreshes the lease.
- ESTOP works with a stale sequence and stays latched until an explicit reset.
- A rejected packet does not refresh the lease or the watchdog.

Python passes the frozen vectors C1-C4, T1 and X1 in `protocol/vectors.py`.
The ESP32 must pass the same six vectors before the layout is frozen.

Questions for the review:

1. Is 150 ms the final lease and 300 ms the final watchdog?
2. Does the ESP32 keep the CRC check, or does it trust a checksum in the radio
   layer only?
3. Do the rover state numbers match the ESP32 firmware states?
4. Is the robot ID 1-3 for the rovers, and 0 reserved for broadcast?

Sign-off: layout v1 frozen by __________ (Team A) and __________ (Team B),
date __________. Then set `status` in `docs/IMPLEMENTATION_STATUS.md` to
"frozen" and move the vectors into the shared firmware test.

## 2. Zone list on ants-arena-v1

The zone list lives in `config/arena_zones.json` with `status: "proposed"`.
Loading it is tested. The file records the map version, who agreed, and any
notes. Change the file, then run:

```powershell
python -m execution.service --hil --zones config/arena_zones.json --seconds 1
```

Questions for the review:

1. Are `station-pickup`, `crossing-main` and `corridor-west` the right zones
   for the demo, and are their node lists complete?
2. Is `N-1-0` the correct hold point for the pickup station, and `N-5-6` for
   the crossing?
3. Is the corridor direction `N-5-3` to `N-5-9` the one the arena uses?
4. Who owns the call when a rover holds at a station and a second rover needs
   the same station?

Sign-off: zone list agreed by __________ (Team A) and __________ (Team B),
date __________. Then set `"status": "agreed"` in `config/arena_zones.json`
and add the names to `"agreed_by"`.

## 3. Speed limit, arena scale and UDP ports

These three values are proposals on the "Risks and decisions" slide of the
Zeroth review (`ANTS Zeroth Review - Team 6.pdf`). They are not frozen yet.
This page records the proposal and what the code does now.

| Item | Zeroth review proposal | Code now | Action to close |
| --- | --- | --- | --- |
| Rover speed limit | About 0.25 m/s for 150 RPM motors | 0.25 m/s in `execution/authority.py`, `execution/supervisor.py` and `perception/frames.py` | Confirm 0.25 m/s, or give the measured value |
| Planner edge timing | Map built in 1 m cells | 0.25 m/s, 6 ticks per 0.15 m cell, 40 ticks per metre in `planning/maps.py` | Confirm speed and tick (benchmarks were re-run on 15 December 2026) |
| Arena and cell pitch | About 0.15 m cells for a 2.5 x 1.7 m arena | 11 x 17 cells at 0.15 m pitch = 1.65 x 2.55 m in `planning/maps.py` | Confirm arena size and cell pitch (A-5.1-1, A-5.1-5) |
| Command rate | About 20 commands a second | `DemoRunner.REFRESH_INTERVAL = 0.05`; `LiveSession.DEFAULT_TICK_S = 0.05`; telemetry 0.1 s | Confirm the rates |
| UDP ports | 5006 rover, 5005 laptop (proposed) | `protocol/network.py`: `ROVER_PORT = 5006`, `LAPTOP_PORT = 5005`; backend and demo use 5005; HIL mock rovers bind 5006 on loopback | Confirm both ports; the ESP32 firmware must listen on 5006 |
| Boot ID rule | Rover counter that only increases (proposed) | Mock rover gives a new boot ID on reboot; authority rejects unknown boot IDs | Confirm the counter rule for the ESP32 |

The arena is now 1.65 x 2.55 m with 0.15 m cells. At 0.25 m/s one cell takes
0.6 s, which is 6 ticks at 100 ms per tick. Edge weights are now 6, 12, 18 and
24 ticks, and the benchmark and report tables were re-run for this scale.
Team A must still confirm these values in writing.

Questions for the review:

1. Is the arena 1.65 x 2.55 m with 0.15 m cells, or another measured size?
2. Is the rover speed limit 0.25 m/s, and does the planner use the same value?
3. Is the command rate 20 per second with 10 telemetry messages per second?
4. Is the UDP port plan 5006 on the rover and 5005 on the laptop final?

Sign-off: values agreed by __________ (Team A) and __________ (Team B),
date __________. Then update `planning/maps.py`, `config/team_b_settings.json`
and `docs/DOCUMENT_ALIGNMENT.md`, and re-run the tests and benchmarks.
