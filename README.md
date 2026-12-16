# ANTS — Autonomous Navigation and Task Swarm

ANTS is an offline-first, vision-guided multi-rover warehouse coordination project. The current repository includes a Python backend foundation, a candidate fixed-point UDP packet codec, and a software UDP/HIL demonstration. ESP32 firmware and physical hardware are not included or validated.

## Requirements

- Python 3.10+
- Git

## Setup (Windows PowerShell)

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Run the backend

```powershell
python -m backend.app.main
```

This remains the normal backend entry point.

## Run the UDP/HIL demo

The demo needs a pose source: a camera or a folder of recorded frames, plus a
calibration file. Without these it prints how to add one and exits.

```powershell
python -m backend.app.demo_runner --camera 0 --homography config/arena_homography.json
```

Use `--frames DIR` instead of `--camera 0` to replay recorded frames in name
order. The calibration file holds four `image_points`, four `world_points` and
a `markers` map from marker ID to robot ID.

`config/arena_homography.json` is a sample calibration file for a software
check. It matches the sample frames in `config/sample_frames/` and maps marker
7 to rover 1, 8 to rover 2 and 9 to rover 3. The sample frames are synthetic.
They do not replace a real camera calibration on the arena.

```powershell
python -m backend.app.demo_runner --frames config/sample_frames --homography config/arena_homography.json
```

The opt-in demo starts a backend UDP server and three software mock rovers. The HIL runner owns **one shared UDP socket** on port 5006 for the rover IDs; telemetry schedules and rover states remain independent. The backend binds localhost port 5005 by default. Use `arm <id>`, then `vel <id> <linear_m_s> <angular_rad_s>`. Other commands are `stop <id>`, `disarm <id>`, `estop <id>`, `reset <id>`, `help`, and `quit`. Press Ctrl+C or enter `quit` to shut down.

VEL is refreshed every 50 ms (20 times a second) while requested and telemetry is sent every 100 ms (10 times a second), as the Zeroth review describes. The demo and supervised HIL path enforce the 150 ms command lease and 300 ms watchdog through `CommandAuthority`; a standalone mock rover without authority keeps its separate one-second inactivity timeout. Endpoint routes expire after three seconds without telemetry.

## Tests

```powershell
python -m pytest backend/tests planning/tests perception/tests execution/tests -q
```

## Task allocation and planning (Team B)

The `planning/` package holds the Team B planner: the arena maps, Hungarian
task allocation, Space-Time A*, CBS with a prioritised fallback, the conflict
checker and the benchmark runner. It is a rebuild of the Phase I planner, which
was not in the repository. See `docs/TEAM_B_VERIFICATION.md` for what was
verified and which settings deviate from the reported ones.

```powershell
python -m planning.verify_maps
python -m planning.benchmark --seeds 20 --repeats 5
```

Map facts: 27 topometric nodes and 32 edges, 75 grid nodes in an 11 x 17 cell arena. The cells are 0.15 m, so the arena is 1.65 m x 2.55 m. The rover speed is 0.25 m/s, so one cell costs 6 ticks and one metre costs 40 ticks. Edges are weighted, so one node is not one tick.

The allocation cost is travel to the pickup, then to the drop-off, plus one
dwell tick, in ticks. It has no battery term and no priority term; those inputs
are still open with Team A. A bounded re-allocation rule moves a task off a
faulted rover. The replan policy is in `config/team_b_settings.json`. That file
is the single place to update when Team A answers; the tests compare it with the
code and fail if the two disagree.

## Section 4 software (Team A)

The software parts of section 4 are in `perception/` and `execution/`; the
hardware parts (inventory, ESP32 firmware, physical safety tests) are not
started. `docs/SECTION_4_SOFTWARE.md` records what runs and what is still open.

`perception/` turns four ArUco marker corners into a world-frame rover pose. It
defines the shared world frame, the homography, the marker offset, the pose
message with its validity words, the jump limit and a latency report. OpenCV is
needed only for marker detection.

`execution/` turns a versioned Team B plan plus a Team A pose into one chassis
command. It holds the supervisory state machine, the command lease and
sequence checks, exclusive zone reservations, the wait-for monitor and thin
FastAPI status/control endpoints.

```powershell
python -m execution.service --status
python -m execution.service --serve
python -m perception.benchmark --frames 200 --markers 3
python -m execution.service --hil --seconds 1
```

`--hil` runs the execution manager and the bridge against three mock rovers over
the real UDP packet path. Add `--serve` to open the status and control API. The
mock rovers check boot identity, sequence and lease, so a rejected packet never
moves a rover.

Add `--camera 0 --homography config/arena_homography.json` to take poses from
the camera instead of the API. The file holds four `image_points`, four
`world_points` and the `markers` map from marker ID to robot ID.

Use `--frames <folder>` instead of `--camera` to replay recorded PNG or JPEG
frames in name order. This runs the whole pose path without a camera.

`--zones config/arena_zones.json` loads the proposed zone list, and `--token`
(or `ANTS_API_TOKEN`) puts a bearer token on every API route. The zone list and
the packet layout need a joint sign-off; see `docs/SIGNOFF_CHECKLIST.md`.

The interactive demo (`python -m backend.app.demo_runner`) uses the same
manager and bridge. It arms the rovers once at start, because a bench operator
jogs them without a planner. After `disarm` or `reset`, the next `vel` arms the
rover again. The demo needs a pose source: run it with `--camera 0 --homography
FILE` or `--frames DIR --homography FILE`. Without one it prints how to add one
and exits.

The benchmark times marker detection on synthetic frames. It is a compute
check, not a camera measurement. `protocol/vectors.py` holds the frozen Python
vectors C1-C4, T1 and X1; the ESP32 must pass the same bytes before the layout
can be frozen.

The HIL runner now starts three mock rovers. `hil/replay.py` replays a JSONL
pose capture into the execution manager.

## Digital Twin dashboard (Team B)

```powershell
npm --prefix frontend install
npm --prefix frontend run build
python -m uvicorn backend.app.dashboard_api:app --host 127.0.0.1 --port 8000
```

Open http://127.0.0.1:8000. The page shows the arena, rover poses and pose age,
the task queue, active and superseded plans, zone reservations and planner
status. It reads state over a WebSocket and sends task/replan requests over
HTTP. It never sends wheel commands.

By default the dashboard listens for live ANTS telemetry on UDP
`127.0.0.1:5005` and shows that data instead of simulated rover motion when
packets arrive. Use `python -m backend.app.dashboard_api --live --hil` to also
start three HIL mock rovers that send UDP telemetry to the dashboard. Use
`--no-live-feed` for simulation only. The telemetry packet has no pose fields:
external live feeds keep the last pose marked STALE unless a pose source is
provided, while `--hil` uses the mock rover ground-truth pose.

The "Save log" link downloads the event feed (`/api/log.csv`).
`/api/tasks.csv` saves the task table and `/api/log.json` saves the full state.
Set `ANTS_DASHBOARD_TOKEN` to require the `X-ANTS-Token` header on task and
replan requests, and `?token=` on the WebSocket. Leave it unset for open reads
on the local network.

For frontend development run `npm --prefix frontend run dev` and open
http://127.0.0.1:5173; Vite proxies `/api` and `/ws` to port 8000.

## Current limitations

- The 28-byte fixed-point packet codec is a candidate, not a frozen firmware interface.
- ESP32 session establishment, ACK handling, and Python/ESP32 interoperability remain unresolved; Python enforces boot identity, sequence freshness and the lease.
- CRC32 detects accidental corruption and does not authenticate packets.
- HIL is Python simulation. No firmware integration, physical testing, wiring validation, or hardware safety claim is made.
