
import sys
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]

if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

import pytest
from app.rover_manager import RoverManager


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
