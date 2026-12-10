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
python backend/app/main.py
```

This remains the normal backend entry point.

## Run the UDP/HIL demo

```powershell
python -m backend.app.demo_runner
```

The opt-in demo starts a backend UDP server and two software mock rovers. The HIL runner owns **one shared UDP socket** for both rover IDs; telemetry schedules and rover states remain independent. The backend binds localhost port 5005 by default. Use `arm <id>`, then `vel <id> <linear_m_s> <angular_rad_s>`. Other commands are `stop <id>`, `disarm <id>`, `estop <id>`, `reset <id>`, `help`, and `quit`. Press Ctrl+C or enter `quit` to shut down.

VEL is refreshed every 200 ms while requested. The Python mock has a separate one-second inactivity timeout; this is a demo behavior, not the packet's `lease_ms` and not validated firmware safety behavior. Endpoint routes expire after three seconds without telemetry.

## Tests

```powershell
python -m pytest backend/tests -q
```

## Current limitations

- The 28-byte fixed-point packet codec is a candidate, not a frozen firmware interface.
- Session establishment, sequence freshness, acknowledgements, and Python/ESP32 interoperability remain unresolved.
- CRC32 detects accidental corruption and does not authenticate packets.
- HIL is Python simulation. No firmware integration, physical testing, wiring validation, or hardware safety claim is made.
