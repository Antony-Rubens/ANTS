"""The demo must arm again after a disarm or an ESTOP reset (section 4.4)."""

import time

import pytest

from backend.app.demo_runner import DemoRunner
from perception.pose_feeder import StaticPoseFeeder


def make_demo(**kwargs):
    return DemoRunner(pose_feeder=StaticPoseFeeder(), **kwargs)


def wait_for(predicate, timeout=3.0, interval=0.01):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


@pytest.fixture
def demo():
    runner = make_demo(port=0, robot_ids=(1,))
    runner.start()
    try:
        assert wait_for(lambda: runner.server.get_endpoint(1) is not None), \
            "no telemetry from the mock rover"
        yield runner
    finally:
        runner.stop()


def jog_to_moving(runner):
    node = runner.hil.nodes[0]
    runner.move(1, 0.2, 0.0)
    assert wait_for(lambda: node.rover.state == "MOVING"), node.rover.state
    return node


def test_move_after_disarm_arms_the_rover_again(demo):
    node = jog_to_moving(demo)
    demo.stop_rover(1)
    assert wait_for(lambda: node.rover.state == "IDLE")

    demo.disarm(1)
    assert wait_for(lambda: node.rover.state == "UNARMED")
    assert wait_for(lambda: demo.bridge._armed.get(1) is False)
    assert demo.execution.rovers["r1"].state == "DISARMED"

    node = jog_to_moving(demo)
    assert node.rover.linear_velocity == pytest.approx(0.2)


def test_move_after_estop_reset_arms_the_rover_again(demo):
    node = jog_to_moving(demo)
    demo.estop(1)
    assert wait_for(lambda: node.rover.state == "ESTOP")
    demo.reset_estop(1)
    assert wait_for(lambda: node.rover.state == "UNARMED")
    assert demo.bridge._armed.get(1) is False

    node = jog_to_moving(demo)
    assert node.rover.linear_velocity == pytest.approx(0.2)
