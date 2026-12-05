
import sys
from pathlib import Path

BACKEND_DIR = Path(__file__).resolve().parents[1]
if str(BACKEND_DIR) not in sys.path:
    sys.path.insert(0, str(BACKEND_DIR))

import pytest
from app.rover import Rover


def test_rover_initialization():
    rover = Rover(1)

    assert rover.robot_id == 1
    assert rover.state == "UNARMED"
    assert rover.battery == 100.0


def test_position_update():
    rover = Rover(1)

    rover.update_position(2.5, 3.0, 1.57)

    assert rover.x == 2.5
    assert rover.y == 3.0
    assert rover.theta == 1.57


def test_velocity_update():
    rover = Rover(1)

    rover.update_velocity(0.5, 0.2)

    assert rover.linear_velocity == 0.5
    assert rover.angular_velocity == 0.2


def test_battery_update():
    rover = Rover(1)

    rover.update_battery(75)

    assert rover.battery == 75


def test_invalid_battery():
    rover = Rover(1)

    with pytest.raises(ValueError):
        rover.update_battery(120)


def test_state_update():
    rover = Rover(1)

    rover.update_state("MOVING")

    assert rover.state == "MOVING"


def test_invalid_state():
    rover = Rover(1)

    with pytest.raises(ValueError):
        rover.update_state("FLYING")
