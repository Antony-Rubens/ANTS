"""Bridge tests: telemetry in, chassis commands out (section 4.4)."""

import pytest

from execution.bridge import RoverBridge, robot_key
from execution.manager import ExecutionManager
from perception.poses import INVALID, VALID, PoseMessage
from protocol.packet import (
    ARM, DISARM, ESTOP, ESTOP_RESET, STOP, TEL_PACKET, VEL, Packet,
)


def pose(robot_id="r1", x=1.0, y=1.0, validity=VALID):
    return PoseMessage(robot_id=robot_id, x_m=x, y_m=y, theta_rad=0.0,
                       t_host_acq=0.0, frame_seq=1, validity=validity)


def plan(robot_id="r1"):
    return {
        "plan_id": "plan-abc",
        "map_version": "ants-arena-v1",
        "robot_id": robot_id,
        "task_id": "T1",
        "status": "SUCCESS",
        "waypoints": [
            {"x_m": 1.2, "y_m": 1.0, "node_id": "N-1-2", "planned_tick": 0},
            {"x_m": 2.0, "y_m": 1.0, "node_id": "N-5-2", "planned_tick": 40},
        ],
        "metadata": {},
    }


def running_manager():
    manager = ExecutionManager(robot_ids=("r1",))
    manager.update_pose(pose(), now=0.0)
    manager.assign_plan(plan(), now=0.0)
    manager.arm("r1", now=0.0)
    return manager


def test_robot_key_maps_protocol_id_to_manager_key():
    assert robot_key(1) == "r1"
    assert robot_key(12) == "r12"


def _vel(packets):
    return [packet for packet in packets if packet.command == VEL]


def test_running_rover_is_armed_then_gets_one_velocity_packet():
    bridge = RoverBridge(running_manager())
    packets = bridge.command_packets(now=0.0)
    assert [packet.command for packet in packets] == [ARM, VEL]
    packet = packets[-1]
    assert packet.robot_id == 1
    assert packet.lease_ms == 150
    assert packet.velocity_mm_s > 0
    assert packet.angular_velocity_mrad_s == 0


def test_arm_is_sent_once_and_velocity_follows_every_tick():
    bridge = RoverBridge(running_manager())
    bridge.command_packets(now=0.0)
    second = bridge.command_packets(now=0.01)
    assert [packet.command for packet in second] == [VEL]
    third = bridge.command_packets(now=0.02)
    assert third[0].sequence == second[0].sequence + 1


def test_invalid_pose_sends_stop_and_holds_the_rover():
    manager = running_manager()
    manager.update_pose(pose(validity=INVALID), now=0.1)
    bridge = RoverBridge(manager)
    packets = bridge.command_packets(now=0.1)
    assert [packet.command for packet in packets] == [STOP]
    assert manager.rovers["r1"].state == "HOLDING"
    assert bridge.command_packets(now=0.2) == []


def test_a_disarmed_rover_is_disarmed_once_and_then_left_alone():
    manager = ExecutionManager(robot_ids=("r1",))
    bridge = RoverBridge(manager)
    packets = bridge.command_packets(now=0.0)
    assert [packet.command for packet in packets] == [DISARM]
    assert bridge.command_packets(now=0.1) == []


def test_new_boot_identity_forces_disarmed_and_drops_the_plan():
    manager = running_manager()
    bridge = RoverBridge(manager)
    telemetry = Packet(robot_id=1, packet_type=TEL_PACKET, session_id=1)
    assert bridge.on_telemetry(telemetry) is True
    assert _vel(bridge.command_packets(now=0.0))

    rebooted = Packet(robot_id=1, packet_type=TEL_PACKET, session_id=2)
    assert bridge.on_telemetry(rebooted) is True
    supervisor = manager.rovers["r1"]
    assert supervisor.state == "DISARMED"
    assert supervisor.plan is None
    assert bridge.command_packets(now=0.1) == []


def test_telemetry_from_an_older_boot_is_ignored():
    manager = running_manager()
    bridge = RoverBridge(manager)
    bridge.on_telemetry(Packet(robot_id=1, packet_type=TEL_PACKET,
                               session_id=5))
    old = Packet(robot_id=1, packet_type=TEL_PACKET, session_id=3)
    assert bridge.on_telemetry(old) is False
    assert manager.rovers["r1"].session_id == 5


def test_unknown_robot_id_is_ignored():
    bridge = RoverBridge(ExecutionManager(robot_ids=("r1",)))
    assert bridge.on_telemetry(Packet(robot_id=9, packet_type=TEL_PACKET,
                                      session_id=1)) is False


def test_a_fault_sends_stop_and_clearing_it_needs_a_new_arm():
    manager = running_manager()
    bridge = RoverBridge(manager)
    manager.fault("r1", "wheel stall")
    assert bridge.command_packets(now=0.0)[0].command == STOP
    manager.clear_fault("r1", now=0.1)
    assert manager.rovers["r1"].state == "READY"
    assert bridge.command_packets(now=0.1) == []
    manager.arm("r1", now=0.2)
    assert _vel(bridge.command_packets(now=0.2))


def test_a_new_plan_supersedes_the_running_one():
    manager = running_manager()
    new_plan = plan()
    new_plan["plan_id"] = "plan-def"
    manager.assign_plan(new_plan, now=0.1)
    supervisor = manager.rovers["r1"]
    assert supervisor.plan["plan_id"] == "plan-def"
    assert supervisor.state == "READY"
    assert manager.status()["rovers"][0]["plan_id"] == "plan-def"


def test_an_assumed_armed_rover_is_re_armed_after_a_disarm():
    manager = running_manager()
    bridge = RoverBridge(manager, assume_armed=True)
    assert [packet.command for packet in bridge.command_packets(now=0.0)] == [VEL]

    manager.disarm("r1")
    assert [packet.command for packet in bridge.command_packets(now=0.1)] == [DISARM]

    manager.update_pose(pose(), now=0.2)
    manager.jog("r1", 0.2, 0.0, now=0.2)
    commands = [packet.command for packet in bridge.command_packets(now=0.2)]
    assert commands == [ARM, VEL]
    assert bridge.command_packets(now=0.2)[0].command == VEL


def test_an_assumed_armed_rover_is_re_armed_after_an_estop_reset():
    manager = running_manager()
    bridge = RoverBridge(manager, assume_armed=True)
    manager.estop("r1")
    assert [packet.command for packet in bridge.command_packets(now=0.0)] == [ESTOP]
    manager.reset_estop("r1")
    assert [packet.command for packet in bridge.command_packets(now=0.1)] == [ESTOP_RESET]
    manager.update_pose(pose(), now=0.2)
    manager.jog("r1", 0.2, 0.0, now=0.2)
    commands = [packet.command for packet in bridge.command_packets(now=0.2)]
    assert commands == [ARM, VEL]


def test_lease_must_be_positive():
    with pytest.raises(ValueError):
        RoverBridge(ExecutionManager(), lease_ms=0)
