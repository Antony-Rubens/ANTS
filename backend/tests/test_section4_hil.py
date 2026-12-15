"""Section 4.4 HIL tests: three mock rovers and recorded pose replay."""

import json
import math

import pytest

from execution.manager import ExecutionManager
from hil.mock_rover import MockRover
from hil.replay import PoseReplay, ReplayError
from hil.udp_runner import HILRunner
from protocol.network import ROVER_PORT
from protocol.packet import TEL_PACKET


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now


def test_hil_runner_drives_three_independent_mock_rovers():
    runner = HILRunner(robot_ids=(1, 2, 3))
    try:
        assert [node.rover.robot_id for node in runner.nodes] == [1, 2, 3]
        runner._nodes_by_id[1].rover.arm()
        runner._nodes_by_id[1].rover.set_velocity(0.2, 0.0)
        assert runner._nodes_by_id[1].rover.state == "MOVING"
        assert runner._nodes_by_id[2].rover.state == "UNARMED"
        assert runner._nodes_by_id[3].rover.state == "UNARMED"
    finally:
        runner.stop()


def test_hil_runner_rejects_duplicate_robot_ids():
    with pytest.raises(ValueError):
        HILRunner(robot_ids=(1, 1))


def test_hil_rover_socket_binds_the_review_rover_port():
    runner = HILRunner(robot_ids=(1,))
    runner.start()
    try:
        assert runner.local_address == ("127.0.0.1", ROVER_PORT)
    finally:
        runner.stop()


def test_reboot_gives_a_new_boot_id_and_never_resumes_motion():
    rover = MockRover(1)
    rover.arm()
    rover.set_velocity(0.3, 0.1)
    boot_id = rover.reboot()

    assert rover.boot_id == boot_id == 2
    assert rover.state == "UNARMED"
    assert rover.linear_velocity == 0.0
    assert rover.angular_velocity == 0.0
    rover.update(0.1)
    assert (rover.x, rover.y, rover.theta) == (0.0, 0.0, 0.0)


def test_telemetry_carries_the_boot_identity():
    runner = HILRunner(robot_ids=(1,))
    try:
        node = runner.nodes[0]
        first = node.telemetry()
        assert first.packet_type == TEL_PACKET
        assert first.session_id == 1
        node.reboot()
        second = node.telemetry()
        assert second.session_id == 2
    finally:
        runner.stop()


def test_replay_gives_the_latest_pose_per_robot():
    replay = PoseReplay([
        {"t_s": 0.0, "robot_id": "r1", "x_m": 1.0, "y_m": 1.0,
         "theta_rad": 0.0},
        {"t_s": 0.1, "robot_id": "r2", "x_m": 2.0, "y_m": 2.0,
         "theta_rad": 0.0},
        {"t_s": 0.2, "robot_id": "r1", "x_m": 1.2, "y_m": 1.0,
         "theta_rad": 0.0},
    ])
    assert replay.duration_s == 0.2
    assert [record["robot_id"] for record in replay.at(0.05)] == ["r1"]
    at_end = replay.at(0.2)
    assert [record["x_m"] for record in at_end] == [1.2, 2.0]
    assert replay.at(5.0)[0]["x_m"] == 1.2


def test_replay_feeds_three_rovers_into_the_execution_manager():
    records = []
    for index in range(5):
        for robot_id, offset in (("r1", 0.0), ("r2", 1.0), ("r3", 2.0)):
            records.append({
                "t_s": index * 0.1,
                "robot_id": robot_id,
                "x_m": 1.0 + index * 0.01,
                "y_m": 1.0 + offset,
                "theta_rad": 0.0,
            })
    replay = PoseReplay(records)
    manager = ExecutionManager(robot_ids=("r1", "r2", "r3"))
    assert replay.feed(manager) == 15

    for robot_id in ("r1", "r2", "r3"):
        pose = manager.rovers[robot_id].pose
        assert pose is not None
        assert pose.validity == "VALID"
        assert math.isclose(pose.x_m, 1.04)


def test_replay_file_round_trip(tmp_path):
    path = tmp_path / "poses.jsonl"
    path.write_text("\n".join([
        json.dumps({"t_s": 0.0, "robot_id": "r1", "x_m": 1.0, "y_m": 1.0,
                    "theta_rad": 0.0}),
        json.dumps({"t_s": 0.1, "robot_id": "r1", "x_m": 1.1, "y_m": 1.0,
                    "theta_rad": 0.0}),
    ]), encoding="utf-8")
    replay = PoseReplay.from_jsonl(path)
    assert len(replay.records) == 2
    assert replay.at(0.1)[0]["x_m"] == 1.1


def test_bad_replay_records_are_rejected(tmp_path):
    with pytest.raises(ReplayError):
        PoseReplay([])
    with pytest.raises(ReplayError):
        PoseReplay([{"t_s": 0.0, "robot_id": "r1", "x_m": 1.0, "y_m": 1.0,
                     "theta_rad": 0.0, "validity": "GOOD"}])
    with pytest.raises(ReplayError):
        PoseReplay([{"t_s": -0.1, "robot_id": "r1", "x_m": 1.0, "y_m": 1.0,
                     "theta_rad": 0.0}])
    broken = tmp_path / "broken.jsonl"
    broken.write_text("{not json}\n", encoding="utf-8")
    with pytest.raises(ReplayError):
        PoseReplay.from_jsonl(broken)


def test_demo_runner_creates_three_rovers_and_accepts_its_own_ids():
    from backend.app.demo_runner import DemoRunner
    from perception.pose_feeder import StaticPoseFeeder

    def make_demo(**kwargs):
        return DemoRunner(pose_feeder=StaticPoseFeeder(), **kwargs)

    runner = make_demo(port=0, robot_ids=(1, 2, 3))
    assert runner.manager.get_rover_count() == 3
    with pytest.raises(ValueError):
        make_demo(port=0, robot_ids=(1, 1))
