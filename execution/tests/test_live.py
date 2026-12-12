"""Live packet path: bridge, authority and mock rovers over real UDP (4.4)."""

import time

import pytest

from execution.live import LiveSession
from execution.manager import ExecutionManager
from perception.pose_feeder import StaticPoseFeeder


def make_demo(*args, **kwargs):
    from backend.app.demo_runner import DemoRunner

    return DemoRunner(*args, pose_feeder=StaticPoseFeeder(), **kwargs)
from hil.udp_runner import HILRunner
from perception.poses import VALID, PoseMessage
from protocol.packet import ARM, VEL, Packet


def plan(robot_id="r1", map_version="ants-arena-v1"):
    return {
        "plan_id": "plan-live",
        "map_version": map_version,
        "robot_id": robot_id,
        "task_id": "T1",
        "status": "SUCCESS",
        "waypoints": [
            {"x_m": 2.0, "y_m": 1.0, "node_id": "N-1-2", "planned_tick": 0},
        ],
        "metadata": {},
    }


def pose(robot_id="r1", x=1.0, y=1.0):
    return PoseMessage(robot_id=robot_id, x_m=x, y_m=y, theta_rad=0.0,
                       t_host_acq=0.0, frame_seq=1, validity=VALID)


def wait_for(predicate, timeout=3.0, interval=0.01):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(interval)
    return False


def pump(session, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        session.step()
        time.sleep(0.01)


@pytest.fixture
def live():
    session = LiveSession(robot_ids=(1,), tick_s=0.01)
    session.start()
    try:
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and 1 not in session.rover_addresses:
            session.step()
            time.sleep(0.01)
        assert 1 in session.rover_addresses, "no telemetry arrived"
        yield session
    finally:
        session.stop()


def arm_and_plan(session, robot_id="r1"):
    session.manager.update_pose(pose(robot_id))
    session.manager.assign_plan(plan(robot_id))
    session.manager.arm(robot_id)


def test_live_session_adopts_the_boot_identity_from_telemetry(live):
    supervisor = live.manager.rovers["r1"]
    assert supervisor.session_id == 1
    assert supervisor.state == "DISARMED"


def test_live_session_moves_the_mock_rover_over_udp(live):
    rover = live.hil.nodes[0].rover
    arm_and_plan(live)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and rover.x < 0.05:
        live.step()
        time.sleep(0.02)
    assert rover.state == "MOVING"
    assert rover.x > 0.05


def test_hold_sends_stop_and_the_mock_rover_stops(live):
    rover = live.hil.nodes[0].rover
    arm_and_plan(live)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and rover.x < 0.02:
        live.step()
        time.sleep(0.02)
    live.manager.hold("r1")
    for _ in range(5):
        live.step()
        time.sleep(0.02)
    assert live.manager.rovers["r1"].state == "HOLDING"
    assert rover.linear_velocity == 0.0
    assert rover.state in ("IDLE", "WATCHDOG")
    moved = rover.x
    for _ in range(5):
        live.step()
        time.sleep(0.02)
    assert rover.x == pytest.approx(moved)


def test_estop_latches_the_rover_and_needs_a_reset(live):
    rover = live.hil.nodes[0].rover
    arm_and_plan(live)
    live.step()
    live.manager.estop("r1")
    for _ in range(5):
        live.step()
        time.sleep(0.02)
    assert rover.state == "ESTOP"
    assert live.manager.rovers["r1"].state == "E_STOP_LATCHED"


def test_a_reboot_is_seen_and_forces_disarmed(live):
    arm_and_plan(live)
    live.step()
    boot_id = live.hil.reboot(1)
    assert boot_id == 2
    assert wait_for(lambda: live.bridge.on_telemetry(
        Packet(robot_id=1, packet_type=2, session_id=boot_id))), \
        "telemetry from the rebooted rover was not accepted"
    pump(live, 0.3)
    supervisor = live.manager.rovers["r1"]
    assert supervisor.session_id == 2
    assert supervisor.state == "DISARMED"
    assert supervisor.plan is None


def test_mock_rover_rejects_a_command_with_the_wrong_boot_identity():
    runner = HILRunner(robot_ids=(1,), enforce_authority=True)
    try:
        node = runner.nodes[0]
        assert node.authority is not None
        with pytest.raises(RuntimeError):
            node.apply(Packet(robot_id=1, packet_type=1, session_id=99,
                              sequence=1, command=ARM))
        node.apply(Packet(robot_id=1, packet_type=1, session_id=1,
                          sequence=1, command=ARM))
        assert node.rover.state == "IDLE"
        # A duplicate sequence must not grant motion twice.
        with pytest.raises(RuntimeError):
            node.apply(Packet(robot_id=1, packet_type=1, session_id=1,
                              sequence=1, command=VEL, velocity_mm_s=100))
    finally:
        runner.stop()


def test_lease_expiry_stops_a_moving_rover():
    runner = HILRunner(robot_ids=(1,), enforce_authority=True)
    try:
        node = runner.nodes[0]
        node.apply(Packet(robot_id=1, packet_type=1, session_id=1,
                          sequence=1, command=ARM))
        node.apply(Packet(robot_id=1, packet_type=1, session_id=1,
                          sequence=2, command=VEL, velocity_mm_s=200))
        assert node.rover.state == "MOVING"
        time.sleep(0.4)  # longer than the 300 ms watchdog
        node.update(0.0)
        assert node.rover.state == "WATCHDOG"
        assert node.rover.linear_velocity == 0.0
    finally:
        runner.stop()


def test_live_session_status_reports_the_packet_counts(live):
    live.step()
    status = live.status()
    assert status["telemetry_packets"] >= 1
    assert status["rovers"][0]["robot_id"] == "r1"


def test_demo_runner_uses_the_same_authority_on_the_hil_path():
    runner = make_demo(port=0, robot_ids=(1,))
    runner.start()
    try:
        node = runner.hil.nodes[0]
        assert node.authority is not None
        assert node.rover.state == "IDLE"  # pre-armed by the bench
        assert wait_for(lambda: runner.server.get_endpoint(1) is not None)
        runner.move(1, 0.1, 0.0)
        assert runner.execution.rovers["r1"].pose is not None
    finally:
        runner.stop()


def test_a_camera_frame_sets_the_manager_pose_without_the_api():
    from perception import aruco
    from perception.benchmark import synthetic_sequence
    from perception.camera_source import CameraPoseSource

    if not aruco.detector_available():
        pytest.skip("OpenCV is not installed")
    matrix, frames, _truth = synthetic_sequence(1, (7,))

    class FakeCapture:
        def read(self):
            return True, frames[0]

        def release(self):
            pass

    from perception.pose_feeder import PoseFeeder

    session = LiveSession(robot_ids=(1,), start_hil=False)
    session.feeder = PoseFeeder(
        session.manager,
        CameraPoseSource(session.manager, matrix, {7: 1}),
        capture=FakeCapture(),
    )
    session.start()
    try:
        session.step()
        pose = session.manager.rovers["r1"].pose
        assert pose is not None and pose.validity == "VALID"
        assert session.status()["pose_updates"] == 1
    finally:
        session.stop()


def test_recorded_frames_feed_the_pose_source_without_a_camera(tmp_path):
    import cv2

    from perception import aruco
    from perception.benchmark import synthetic_sequence
    from perception.camera_source import CameraPoseSource

    if not aruco.detector_available():
        pytest.skip("OpenCV is not installed")
    matrix, frames, _truth = synthetic_sequence(2, (7,))
    for index, frame in enumerate(frames):
        cv2.imwrite(str(tmp_path / f"frame_{index:03d}.png"), frame)

    session = LiveSession(robot_ids=(1,), start_hil=False,
                          frames=str(tmp_path))
    session.set_pose_source(CameraPoseSource(session.manager, matrix, {7: 1}))
    session.start()
    try:
        first = session.step()
        session.step()
        assert session.status()["pose_updates"] == 2
        assert session.status()["camera_errors"] == 0
        assert session.status()["frames"] == str(tmp_path)
        assert session.manager.rovers["r1"].pose.validity == "VALID"
        assert first == [] or first is not None
    finally:
        session.stop()


def test_served_app_assigns_a_plan_and_a_pose():
    from fastapi.testclient import TestClient

    from execution.service import create_app

    manager = ExecutionManager(robot_ids=("r1",))
    client = TestClient(create_app(manager))
    assert client.post("/api/poses", json={"robot_id": "r1", "x_m": 1.0,
                                           "y_m": 1.0}).status_code == 200
    response = client.post("/api/plans", json=plan())
    assert response.status_code == 200
    assert response.json()["result"]["plan_id"] == "plan-live"
    assert client.post("/api/rovers/r1/arm").status_code == 200
    assert manager.rovers["r1"].state == "RUNNING"
    assert client.post("/api/plans", json={**plan(), "status": "FAILURE"}
                       ).status_code == 409
