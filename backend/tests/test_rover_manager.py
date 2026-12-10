
import sys
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]

if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

import pytest
from app.rover_manager import RoverManager
from protocol.packet import Packet, TEL_PACKET


def test_register_rover():
    manager = RoverManager()

    rover = manager.register_rover(1)

    assert rover.robot_id == 1
    assert manager.get_rover_count() == 1


def test_register_multiple_rovers():
    manager = RoverManager()

    manager.register_rover(1)
    manager.register_rover(2)

    assert manager.get_rover_count() == 2


def test_duplicate_rover_registration():
    manager = RoverManager()

    manager.register_rover(1)

    with pytest.raises(ValueError):
        manager.register_rover(1)


def test_invalid_robot_id():
    manager = RoverManager()

    with pytest.raises(ValueError):
        manager.register_rover(256)


def test_get_unknown_rover():
    manager = RoverManager()

    with pytest.raises(KeyError):
        manager.get_rover(99)


def test_update_rover_state():
    manager = RoverManager()
    manager.register_rover(1)

    manager.update_rover_state(1, "MOVING")

    status = manager.get_rover_status(1)

    assert status["state"] == "MOVING"


def test_get_all_rover_status():
    manager = RoverManager()

    manager.register_rover(1)
    manager.register_rover(2)

    statuses = manager.get_all_rover_status()

    assert len(statuses) == 2
    assert statuses[1]["robot_id"] == 1
    assert statuses[2]["robot_id"] == 2


def test_initial_rover_count():
    manager = RoverManager()

    assert manager.get_rover_count() == 0


def test_telemetry_updates_velocity_faults_and_state_atomically():
    manager = RoverManager()
    manager.register_rover(7)
    before = manager.get_rover_status(7)

    manager.update_rover_telemetry(Packet(
        robot_id=7,
        packet_type=TEL_PACKET,
        velocity_mm_s=1250,
        angular_velocity_mrad_s=-500,
        fault_flags=3,
        rover_state=2,
    ))

    status = manager.get_rover_status(7)
    assert status["state"] == "MOVING"
    assert status["velocity"] == {"linear": 1.25, "angular": -0.5}
    assert status["fault_flags"] == 3
    assert status["battery"] == before["battery"]
    assert status["position"] == before["position"]


@pytest.mark.parametrize("field, value", [
    ("velocity_mm_s", "invalid"),
    ("angular_velocity_mrad_s", "invalid"),
    ("rover_state", 99),
])
def test_invalid_telemetry_leaves_all_rover_fields_unchanged(field, value):
    manager = RoverManager()
    manager.register_rover(7)
    manager.update_rover_state(7, "IDLE")
    before = manager.get_rover_status(7)

    fields = {
        "robot_id": 7,
        "packet_type": TEL_PACKET,
        "velocity_mm_s": 1000,
        "angular_velocity_mrad_s": 500,
        "fault_flags": 3,
        "rover_state": 2,
    }
    fields[field] = value
    with pytest.raises(ValueError, match="Invalid telemetry"):
        manager.update_rover_telemetry(Packet(**fields))

    assert manager.get_rover_status(7) == before
