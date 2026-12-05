
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import pytest
from hil.mock_rover import MockRover


def test_initial_state():
    rover = MockRover(1)

    assert rover.robot_id == 1
    assert rover.state == "UNARMED"
    assert rover.x == 0.0


def test_arm_rover():
    rover = MockRover(1)

    rover.arm()

    assert rover.state == "IDLE"


def test_cannot_move_before_arming():
    rover = MockRover(1)

    with pytest.raises(RuntimeError):
        rover.set_velocity(0.5, 0.0)


def test_set_velocity():
    rover = MockRover(1)
    rover.arm()

    rover.set_velocity(0.5, 0.0)

    assert rover.linear_velocity == 0.5
    assert rover.state == "MOVING"


def test_forward_movement():
    rover = MockRover(1)
    rover.arm()
    rover.set_velocity(1.0, 0.0)

    rover.update(2.0)

    assert rover.x == pytest.approx(2.0)
    assert rover.y == pytest.approx(0.0)


def test_stop_rover():
    rover = MockRover(1)
    rover.arm()
    rover.set_velocity(1.0, 0.0)

    rover.stop()

    assert rover.linear_velocity == 0.0
    assert rover.state == "IDLE"


def test_emergency_stop():
    rover = MockRover(1)
    rover.arm()
    rover.set_velocity(1.0, 0.0)

    rover.emergency_stop()

    assert rover.state == "ESTOP"
    assert rover.linear_velocity == 0.0


def test_invalid_time_step():
    rover = MockRover(1)

    with pytest.raises(ValueError):
        rover.update(-1.0)


def test_telemetry():
    rover = MockRover(1)

    telemetry = rover.get_telemetry()

    assert telemetry["robot_id"] == 1
    assert telemetry["state"] == "UNARMED"
    assert telemetry["battery"] == 100.0
