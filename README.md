<<<<<<< HEAD
# ANTS — Team B Software Foundation

Initial software workspace for the ANTS rover project.

## Current scope
This starter contains a minimal Python backend, tests, and package locations for protocol,
HIL simulation, and ESP32 firmware. This is **Task 1 only**.

It does NOT yet implement rover control, UDP, the 28-byte protocol, CRC validation,
HIL behaviour, or ESP32 firmware.

## Requirements
- Python 3.10+
- Git
- VS Code (recommended)

## Setup (Windows PowerShell)
```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
```

## Run backend
```powershell
python backend/app/main.py
```

## Run tests
```powershell
python -m pytest backend/tests -v
```

## Layout
```text
ANTS/
├── backend/
│   ├── app/
│   │   ├── __init__.py
│   │   └── main.py
│   └── tests/
│       └── test_main.py
├── protocol/
│   └── __init__.py
├── hil/
│   └── __init__.py
├── rover/
│   └── firmware/
│       └── README.md
├── docs/
│   └── IMPLEMENTATION_STATUS.md
├── requirements.txt
├── .gitignore
└── README.md
```

Implement and test one feature at a time. Do not mark a feature complete until its tests
or hardware evidence have been reviewed.
=======
# ANTS
>>>>>>> origin/main
