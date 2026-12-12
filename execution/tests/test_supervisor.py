"""Supervisory state machine tests for section 4.4."""

import pytest

from execution.supervisor import (
    DISARMED,
    E_STOP_LATCHED,
    FAULT,
    HOLDING,
    IDLE,
    READY,
    RUNNING,
    PlanRejected,
    Supervisor,
)
from perception.poses import DEGRADED, INVALID, STALE, VALID, PoseMessage

MAP = "ants-arena-v1"


def pose(x=1.0, y=1.0, theta=0.0, validity=VALID, robot_id="r1"):
    return PoseMessage(robot_id=robot_id, x_m=x, y_m=y, theta_rad=theta,
                       t_host_acq=0.0, frame_seq=1, validity=validity)


def plan(status="SUCCESS", robot_id="r1", waypoints=None):
    if waypoints is None:
        waypoints = [
            {"x_m": 1.2, "y_m": 1.0, "node_id": "N-1-2", "planned_tick": 0},
            {"x_m": 2.0, "y_m": 1.0, "node_id": "N-5-2", "planned_tick": 40},
        ]
    return {
        "plan_id": "plan-abc",
        "map_version": MAP,
        "robot_id": robot_id,
        "task_id": "T1",
        "status": status,
        "waypoints": waypoints,
        "metadata": {},
    }


def ready_supervisor():
    supervisor = Supervisor("r1")
    supervisor.update_pose(pose(), now=0.0)
    supervisor.set_plan(plan(), now=0.0)
    return supervisor


def test_plan_that_is_not_success_is_never_executed():
    supervisor = Supervisor("r1")
    supervisor.update_pose(pose(), now=0.0)
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(status="NO_PATH"), now=0.0)
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(waypoints=[]), now=0.0)


def test_plan_for_another_robot_or_map_is_rejected():
    supervisor = Supervisor("r1")
    supervisor.update_pose(pose(), now=0.0)
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(robot_id="r2"), now=0.0)
    other_map = plan()
    other_map["map_version"] = "ants-arena-v0"
    with pytest.raises(PlanRejected):
        supervisor.set_plan(other_map, now=0.0)


def test_unordered_waypoint_ticks_are_rejected():
    supervisor = Supervisor("r1")
    supervisor.update_pose(pose(), now=0.0)
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(waypoints=[
            {"x_m": 1.2, "y_m": 1.0, "node_id": "A", "planned_tick": 40},
            {"x_m": 2.0, "y_m": 1.0, "node_id": "B", "planned_tick": 10},
        ]), now=0.0)


def test_plan_needs_a_valid_pose():
    supervisor = Supervisor("r1")
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(), now=0.0)
    supervisor.update_pose(pose(validity=STALE), now=0.0)
    with pytest.raises(PlanRejected):
        supervisor.set_plan(plan(), now=0.0)


def test_ready_then_running_sends_a_forward_command():
    supervisor = ready_supervisor()
    assert supervisor.state == READY
    supervisor.arm(now=0.0)
    assert supervisor.state == RUNNING
    command = supervisor.command(now=0.0)
    assert command["linear_m_s"] > 0
    assert command["angular_rad_s"] == 0


def test_rover_turns_in_place_when_heading_is_wrong():
    supervisor = Supervisor("r1")
    supervisor.update_pose(pose(theta=1.0), now=0.0)
    supervisor.set_plan(plan(), now=0.0)
    supervisor.arm(now=0.0)
    command = supervisor.command(now=0.0)
    assert command["linear_m_s"] == 0
    assert command["angular_rad_s"] < 0


def test_arrival_at_the_last_waypoint_completes_the_plan():
    supervisor = ready_supervisor()
    supervisor.arm(now=0.0)
    supervisor.update_pose(pose(x=1.99, y=1.0), now=0.5)
    command = supervisor.command(now=0.5)
    assert command["done"] is True
    assert command["linear_m_s"] == 0
    assert supervisor.state == IDLE


def test_stale_pose_holds_the_rover():
    supervisor = ready_supervisor()
    supervisor.arm(now=0.0)
    supervisor.update_pose(pose(validity=STALE), now=0.1)
    assert supervisor.state == HOLDING
    assert supervisor.command(now=0.1) is None
    supervisor.update_pose(pose(validity=DEGRADED), now=0.2)
    supervisor.resume(now=0.2)
    assert supervisor.state == RUNNING


def test_invalid_pose_never_produces_a_command():
    supervisor = ready_supervisor()
    supervisor.arm(now=0.0)
    supervisor.update_pose(pose(validity=INVALID), now=0.1)
    assert supervisor.command(now=0.1) is None


def test_new_boot_identity_drops_authority_and_the_plan():
    supervisor = ready_supervisor()
    supervisor.arm(now=0.0)
    supervisor.new_session(42, now=1.0)
    assert supervisor.state == DISARMED
    assert supervisor.plan is None
    assert "replan" in supervisor.reason


def test_estop_latches_and_reset_returns_a_safe_state():
    supervisor = ready_supervisor()
    supervisor.arm(now=0.0)
    assert supervisor.estop() == E_STOP_LATCHED
    assert supervisor.command(now=0.1) is None
    with pytest.raises(RuntimeError):
        supervisor.arm(now=0.1)
    supervisor.reset_estop()
    assert supervisor.state == READY
    assert supervisor.command(now=0.2) is None


def test_fault_holds_state_until_cleared():
    supervisor = ready_supervisor()
    supervisor.fault("wheel stall")
    assert supervisor.state == FAULT
    assert supervisor.command(now=0.1) is None
    supervisor.clear_fault(now=0.2)
    assert supervisor.state == READY


def test_status_maps_to_esp32_states():
    supervisor = ready_supervisor()
    assert supervisor.status()["esp32_state"] == "IDLE"
    supervisor.arm(now=0.0)
    assert supervisor.status()["esp32_state"] == "MOVING"
