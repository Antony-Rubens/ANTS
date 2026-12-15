"""Live UDP telemetry tests for the Digital Twin dashboard (section 5.5)."""

import socket
import time

from fastapi.testclient import TestClient

from backend.app.dashboard_api import create_app
from backend.app.dashboard_live import LiveTelemetryFeed
from backend.app.operator_world import OperatorWorld, POSE_STALE, POSE_VALID
from protocol.packet import Packet, TEL_PACKET, encode_packet


def telemetry_packet(robot_id=1, session_id=9, sequence=4, velocity_mm_s=250,
                     angular_velocity_mrad_s=-125, battery_mv=7200,
                     fault_flags=0, rover_state=2):
    return Packet(
        robot_id=robot_id,
        packet_type=TEL_PACKET,
        session_id=session_id,
        sequence=sequence,
        velocity_mm_s=velocity_mm_s,
        angular_velocity_mrad_s=angular_velocity_mrad_s,
        battery_mv=battery_mv,
        lease_ms=150,
        fault_flags=fault_flags,
        command=0,
        rover_state=rover_state,
    )


def wait_for(predicate, timeout=2.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return predicate()


def test_live_feed_applies_udp_telemetry_to_rover():
    world = OperatorWorld()
    feed = LiveTelemetryFeed(world, host="127.0.0.1", port=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    feed.start()
    try:
        datagram = encode_packet(telemetry_packet(
            session_id=9, sequence=4, velocity_mm_s=250,
            angular_velocity_mrad_s=-125, battery_mv=7200, rover_state=2,
        ))
        sock.sendto(datagram, feed.local_address)
        assert wait_for(lambda: world.rovers["r1"]["source"] == "LIVE_UDP")
    finally:
        sock.close()
        feed.stop()

    rover = world.rovers["r1"]
    assert rover["state"] == "MOVING"
    assert rover["safety_state"] == "NOMINAL"
    assert rover["linear_m_s"] == 0.25
    assert rover["angular_rad_s"] == -0.125
    assert rover["battery_mv"] == 7200
    assert rover["battery"] == 97.3
    assert rover["session_id"] == 9
    assert rover["sequence"] == 4
    assert rover["comm"] == "ONLINE"
    assert rover["source"] == "LIVE_UDP"
    snapshot = world.snapshot()
    assert snapshot["live_feed"]["source"] == "LIVE_UDP"
    assert snapshot["live_feed"]["packets"] >= 1
    assert snapshot["live_feed"]["last_packet_age_s"] is not None
    assert any(event["kind"] == "LIVE_TELEMETRY" for event in snapshot["events"])


def test_live_feed_counts_invalid_packets_without_changing_state():
    world = OperatorWorld()
    feed = LiveTelemetryFeed(world, host="127.0.0.1", port=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    feed.start()
    try:
        sock.sendto(b"not-a-packet", feed.local_address)
        assert wait_for(lambda: feed.invalid_packets == 1)
    finally:
        sock.close()
        feed.stop()

    snapshot = world.snapshot()
    assert snapshot["live_feed"]["source"] == "SIMULATION"
    assert snapshot["live_feed"]["invalid_packets"] == 1
    assert snapshot["live_feed"]["packets"] == 0


def test_live_step_does_not_overwrite_udp_state_or_invent_a_pose():
    world = OperatorWorld()
    world.apply_telemetry(telemetry_packet(rover_state=2))
    world.step()
    rover = world.rovers["r1"]
    assert rover["state"] == "MOVING"
    assert rover["linear_m_s"] == 0.25
    assert rover["source"] == "LIVE_UDP"
    assert rover["comm"] == "ONLINE"
    assert rover["localization"] == POSE_STALE


def test_live_pose_marks_position_current_and_survives_step():
    world = OperatorWorld()
    world.apply_telemetry(telemetry_packet(rover_state=2))
    world.apply_live_pose("r1", 0.3, 0.6, 1.25, now=time.time())
    world.step()
    rover = world.rovers["r1"]
    assert rover["x_m"] == 0.3
    assert rover["y_m"] == 0.6
    assert rover["theta_rad"] == 1.25
    assert rover["localization"] == POSE_VALID
    assert rover["pose_source"] == "HIL_TRUTH"
    assert rover["source"] == "LIVE_UDP"


def test_app_lifespan_starts_live_feed_and_serves_udp_state():
    world = OperatorWorld()
    app = create_app(world, live_feed=True, live_host="127.0.0.1", live_port=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        with TestClient(app) as client:
            feed = app.state.feed
            assert feed is not None
            assert feed.local_address is not None
            sock.sendto(
                encode_packet(telemetry_packet(robot_id=2, rover_state=1)),
                feed.local_address,
            )
            assert wait_for(
                lambda: world.rovers["r2"]["source"] == "LIVE_UDP"
            )
            state = client.get("/api/state").json()
            rover = next(r for r in state["rovers"] if r["robot_id"] == "r2")
            assert rover["source"] == "LIVE_UDP"
            assert rover["state"] == "IDLE"
            config = client.get("/api/config").json()
            assert config["live_feed_configured"] is True
            assert config["live_feed_enabled"] is True
            assert config["live_feed_source"] == "LIVE_UDP"
            assert config["controls_wheels"] is False
    finally:
        sock.close()
