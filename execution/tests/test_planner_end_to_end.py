"""Planner plan to mock-rover motion on one clock (section 4.4)."""

import math
import time

import pytest

from execution.live import LiveSession
from execution.manager import ExecutionManager
from execution.planner import arena_for, route_plan
from hil.truth import place_rover, publish_truth


def pump_until(live, predicate, timeout=10.0, interval=0.01):
    """Run the live loop until the condition holds or time runs out."""

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        live.step()
        if predicate():
            return True
        time.sleep(interval)
    return False


def test_a_planner_route_moves_a_mock_rover_to_its_goal():
    arena = arena_for()
    start_node = "N-1-0"
    neighbour, _ticks, _zone = min(arena.neighbours(start_node),
                                   key=lambda item: item[1])
    start = arena.node(start_node)
    goal = arena.node(neighbour)

    plan = route_plan(arena, "r1", "T-E2E", start_node, neighbour)
    assert plan["status"] == "SUCCESS"
    assert plan["map_version"] == arena.map_version
    assert plan["waypoints"][-1]["node_id"] == neighbour

    manager = ExecutionManager(robot_ids=("r1",), max_speed_m_s=0.6)
    live = LiveSession(robot_ids=(1,), manager=manager, tick_s=0.01)
    live.start()
    try:
        assert pump_until(live, lambda: 1 in live.rover_addresses), "no telemetry"
        place_rover(live.hil, 1, start.x_m, start.y_m)
        publish_truth(manager, live.hil, time.monotonic())
        manager.assign_plan(plan)
        manager.arm("r1")

        def finished():
            publish_truth(manager, live.hil, time.monotonic())
            return manager.rovers["r1"].state == "IDLE"

        assert pump_until(live, finished), manager.rovers["r1"].status()
        rover = live.hil.nodes[0].rover
        assert math.hypot(rover.x - goal.x_m, rover.y - goal.y_m) < 0.15
        assert live.invalid_telemetry == 0
    finally:
        live.stop()


def test_an_unknown_goal_returns_a_failed_plan_that_execution_refuses():
    from execution.supervisor import PlanRejected

    arena = arena_for()
    plan = route_plan(arena, "r1", "T-BAD", "N-1-0", "N-99-99")
    assert plan["status"] == "INVALID_INPUT"
    assert plan["waypoints"] == []

    manager = ExecutionManager(robot_ids=("r1",))
    with pytest.raises(PlanRejected, match="not SUCCESS"):
        manager.assign_plan(plan)


def test_only_arena_v1_has_a_builder():
    from execution.planner import ArenaNotFound

    assert arena_for().map_version == "ants-arena-v1"
    with pytest.raises(ArenaNotFound):
        arena_for("some-other-map")
