"""Frozen public test vectors for the candidate UDP v1 layout (section 4.4).

The hex strings are golden values. They are not built from the codec at run
time, so any change to the field order, the byte order, the magic, the version
or the CRC breaks the test on purpose. Python must pass these before the same
vectors can be tried on the ESP32.

| ID | Packet | Meaning |
| --- | --- | --- |
| C1 | command | ARM for robot 1, lease 150 ms |
| C2 | command | VEL 250 mm/s straight for robot 1 |
| C3 | command | VEL 0 mm/s and -500 mrad/s for robot 2 |
| C4 | command | ESTOP for robot 3 |
| T1 | telemetry | robot 1 MOVING, battery 7400 mV |
| X1 | bad packet | CRC byte changed: must be rejected |
"""

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class Vector:
    vector_id: str
    description: str
    hex: str
    valid: bool
    expected: Optional[dict] = None

    def data(self):
        return bytes.fromhex(self.hex)


VECTORS = (
    Vector(
        "C1", "ARM, robot 1, session 0xA1B2C3D4, sequence 1",
        "aa010101d4c3b2a101000000000000000000960000000300eb42dd09",
        True,
        {"packet_type": 1, "robot_id": 1, "session_id": 0xA1B2C3D4,
         "sequence": 1, "command": 3, "lease_ms": 150},
    ),
    Vector(
        "C2", "VEL 250 mm/s straight, robot 1",
        "aa010101d4c3b2a102000000fa0000000000960000000100ee9299bc",
        True,
        {"packet_type": 1, "robot_id": 1, "sequence": 2,
         "velocity_mm_s": 250, "angular_velocity_mrad_s": 0, "command": 1},
    ),
    Vector(
        "C3", "VEL 0 mm/s and -500 mrad/s, robot 2",
        "aa010102d4c3b2a10300000000000cfe00009600000001006f7f5d83",
        True,
        {"packet_type": 1, "robot_id": 2, "sequence": 3,
         "velocity_mm_s": 0, "angular_velocity_mrad_s": -500, "command": 1},
    ),
    Vector(
        "C4", "ESTOP, robot 3",
        "aa010103d4c3b2a10400000000000000000000000000050058cc250a",
        True,
        {"packet_type": 1, "robot_id": 3, "sequence": 4, "command": 5},
    ),
    Vector(
        "T1", "telemetry, robot 1 MOVING, battery 7400 mV",
        "55010201d4c3b2a10900000000000000e81c0000000000026afa2cb4",
        True,
        {"packet_type": 2, "robot_id": 1, "sequence": 9,
         "battery_mv": 7400, "rover_state": 2},
    ),
    Vector(
        "X1", "C1 with the first CRC byte changed",
        "aa010101d4c3b2a101000000000000000000960000000300eb42dd08",
        False,
        None,
    ),
)


def get(vector_id):
    for vector in VECTORS:
        if vector.vector_id == vector_id:
            return vector
    raise KeyError(f"unknown vector {vector_id}")
