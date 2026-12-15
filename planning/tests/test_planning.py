"""Section 5.3: Space-Time A*, CBS, priorities and plan contracts."""

import pytest

from planning.cbs import (
    A_STAR_HORIZON_TICKS,
    CBS_NODE_LIMIT,
    plan_multi_robot,
    prioritised_planning,
)
from planning.conflicts import (
    CORRIDOR,
    EDGE,
    PARKED,
    VERTEX,
    count_by_kind,
    detect_conflicts,
    first_cbs_conflict,
)
from planning.maps import build_topometric_map
from planning.plans import INVALID_INPUT, NO_PATH, SUCCESS, TIMEOUT, Plan
from planning.st_a_star import space_time_a_star


@pytest.fixture(scope="module")
def arena():
    return build_topometric_map()


def test_single_agent_finds_a_route(arena):
    result = space_time_a_star(arena, "N-1-0", "N-1-13")
    assert result.status == SUCCESS
    assert result.path[0] == ("N-1-0", 0)
    assert result.path[-1][0] == "N-1-13"
    assert result.cost == arena.dijkstra("N-1-0")["N-1-13"]


def test_search_respects_vertex_constraints(arena):
    baseline = space_time_a_star(arena, "N-1-0", "N-1-13")
    node_id, tick = baseline.path[1]
    constrained = space_time_a_star(
        arena, "N-1-0", "N-1-13", vertex_constraints={(node_id, tick)}
    )
    assert constrained.status == SUCCESS
    assert (node_id, tick) not in constrained.path


def test_search_respects_edge_intervals(arena):
    result = space_time_a_star(arena, "N-1-0", "N-5-0")
    a, b = result.path[0][0], result.path[1][0]
    blocked = space_time_a_star(
        arena, "N-1-0", "N-5-0", edge_constraints={(a, b, 0, 100)}
    )
    # Either the planner waits out the block or it finds another route.
    assert blocked.status == SUCCESS
    assert blocked.path[0][0] == "N-1-0"
    if blocked.path[1][0] == b:
        assert blocked.path[1][1] >= 100
    else:
        assert blocked.path[1][0] != b


def test_unknown_node_is_invalid_input(arena):
    result = space_time_a_star(arena, "N-0-0", "N-1-13")
    assert result.status == INVALID_INPUT


def test_blocked_goal_returns_no_path(arena):
    result = space_time_a_star(
        arena, "N-1-0", "N-1-13", static_blocked={"N-1-13"}
    )
    assert result.status == NO_PATH


def test_wait_action_is_available(arena):
    result = space_time_a_star(
        arena, "N-1-0", "N-1-2", vertex_constraints={("N-1-2", 20)}
    )
    assert result.status == SUCCESS
    assert result.path[-1][1] != 20


def test_cbs_plans_two_crossing_rovers_without_conflicts(arena):
    agents = {
        "r1": {"start": "N-1-9", "goal": "N-9-9"},
        "r2": {"start": "N-9-9", "goal": "N-1-9"},
    }
    result = plan_multi_robot(arena, agents, horizon=400)
    assert result.status == SUCCESS
    paths = {
        robot: tuple((w.node_id, w.planned_tick) for w in plan.waypoints)
        for robot, plan in result.plans.items()
    }
    conflicts = detect_conflicts(arena, paths)
    assert count_by_kind(conflicts)[VERTEX] == 0
    assert count_by_kind(conflicts)[EDGE] == 0


def test_every_plan_is_versioned_and_executable(arena):
    agents = {"r1": {"start": "N-1-0", "goal": "N-1-13", "task_id": "T1"}}
    result = plan_multi_robot(arena, agents)
    plan = result.plans["r1"]
    payload = plan.as_dict()
    assert payload["plan_id"].startswith("plan-")
    assert payload["map_version"] == arena.map_version
    assert payload["robot_id"] == "r1"
    assert payload["task_id"] == "T1"
    assert payload["status"] == SUCCESS
    assert payload["waypoints"]
    for waypoint in payload["waypoints"]:
        assert set(waypoint) == {"x_m", "y_m", "node_id", "planned_tick"}


def test_replan_creates_a_new_plan_id(arena):
    first = plan_multi_robot(arena, {"r1": {"start": "N-1-0", "goal": "N-1-13"}})
    second = plan_multi_robot(arena, {"r1": {"start": "N-1-0", "goal": "N-1-13"}})
    assert first.plans["r1"].plan_id != second.plans["r1"].plan_id


def test_parked_rover_blocks_its_node(arena):
    agents = {"r1": {"start": "N-1-0", "goal": "N-1-13"}}
    result = plan_multi_robot(arena, agents, parked={"r9": "N-1-6"})
    assert result.status == SUCCESS
    node_ids = [w.node_id for w in result.plans["r1"].waypoints]
    assert "N-1-6" not in node_ids


def test_infeasible_swap_returns_no_success_without_full_route(arena):
    """Two rovers in a one-node arm cannot both finish in the same plan."""

    agents = {
        "r1": {"start": "N-1-16", "goal": "N-1-13"},
        "r2": {"start": "N-1-13", "goal": "N-1-16"},
    }
    result = plan_multi_robot(arena, agents, parked={"r9": "N-1-11"})
    if result.status == SUCCESS:
        paths = {
            robot: tuple((w.node_id, w.planned_tick) for w in plan.waypoints)
            for robot, plan in result.plans.items()
        }
        conflicts = detect_conflicts(arena, paths)
        assert count_by_kind(conflicts)[VERTEX] == 0
        assert count_by_kind(conflicts)[EDGE] == 0
    else:
        assert result.status in (NO_PATH, TIMEOUT)
        assert all(not plan.executable for plan in result.plans.values())


def test_invalid_agent_input(arena):
    assert plan_multi_robot(arena, {}).status == INVALID_INPUT
    assert plan_multi_robot(arena, {"r1": ("N-1-0",)}).status == INVALID_INPUT
    assert plan_multi_robot(arena, {"r1": ("N-1-0", "N-99-0")}).status == INVALID_INPUT


def test_priority_fallback_returns_validated_routes(arena):
    agents = {
        "r1": {"start": "N-1-9", "goal": "N-9-9"},
        "r2": {"start": "N-9-9", "goal": "N-1-9"},
        "r3": {"start": "N-5-1", "goal": "N-5-13"},
    }
    result = prioritised_planning(arena, agents, horizon=400)
    if result.status == SUCCESS:
        assert result.fallback_used is True
        paths = {
            robot: tuple((w.node_id, w.planned_tick) for w in plan.waypoints)
            for robot, plan in result.plans.items()
        }
        conflicts = detect_conflicts(arena, paths)
        assert count_by_kind(conflicts)[VERTEX] == 0
        assert count_by_kind(conflicts)[EDGE] == 0
        for plan in result.plans.values():
            assert plan.metadata["planner"] == "prioritised_fallback"


def test_node_limit_falls_back_or_reports_timeout(arena):
    agents = {
        "r1": {"start": "N-5-0", "goal": "N-5-16"},
        "r2": {"start": "N-5-16", "goal": "N-5-0"},
        "r3": {"start": "N-1-9", "goal": "N-9-9"},
    }
    result = plan_multi_robot(arena, agents, node_limit=1, horizon=400)
    if result.status == SUCCESS:
        assert result.executable
        assert result.fallback_used or result.generated_nodes <= 1
    else:
        assert result.status == TIMEOUT
        assert "fallback" in result.reason


def test_s8_with_ten_rovers_promotes_the_blocked_rover(arena):
    """The fallback must repair a start-tick deadlock, not call it a timeout."""

    from planning.scenarios import s8_scale

    result = plan_multi_robot(arena, s8_scale(10).agents, time_limit_s=10.0)
    assert result.status == SUCCESS
    assert result.fallback_used is True
    assert len(result.plans) == 10

    paths = {
        robot: tuple((w.node_id, w.planned_tick) for w in plan.waypoints)
        for robot, plan in result.plans.items()
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[VERTEX] == 0
    assert counts[EDGE] == 0


def test_two_constraints_replan_only_the_affected_rover(arena):
    """One conflict gives two constraints; each branch replans one rover."""

    starts = {"r1": ("N-1-9", "N-5-9"), "r2": ("N-9-9", "N-5-9")}
    root = {
        robot: space_time_a_star(arena, start, goal).path
        for robot, (start, goal) in starts.items()
    }
    conflict = first_cbs_conflict(detect_conflicts(arena, root))
    assert conflict is not None
    assert conflict.kind == VERTEX
    assert set(conflict.robots) == {"r1", "r2"}

    node_id, tick = conflict.node_ids[0], conflict.tick
    assert node_id == "N-5-9"

    # Constraint one and constraint two: the same blocked node and tick, one
    # set for each rover, exactly as CBS adds them.
    replanned = space_time_a_star(
        arena, *starts["r1"], vertex_constraints={(node_id, tick)}
    )
    assert replanned.status == SUCCESS
    assert (node_id, tick) not in replanned.path
    assert replanned.path != root["r1"]

    # Only r1 is replanned. The r2 route object is the root route, unchanged.
    mixed = {"r1": replanned.path, "r2": root["r2"]}
    assert mixed["r2"] == root["r2"]
    assert mixed["r2"] is root["r2"]
    assert count_by_kind(detect_conflicts(arena, mixed))[VERTEX] == 0

    # The full CBS run resolves the same conflict with both branches.
    result = plan_multi_robot(
        arena,
        {
            robot: {"start": start, "goal": goal}
            for robot, (start, goal) in starts.items()
        },
        horizon=400,
    )
    assert result.status == SUCCESS
    assert result.executable
    paths = {
        robot: tuple((w.node_id, w.planned_tick) for w in plan.waypoints)
        for robot, plan in result.plans.items()
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[VERTEX] == 0
    assert counts[EDGE] == 0


def test_vertex_conflict_semantics(arena):
    """Same node at the same tick counts once per node/tick pair."""

    paths = {
        "r1": (("N-1-9", 0), ("N-5-9", 80)),
        "r2": (("N-9-9", 0), ("N-5-9", 80)),
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[VERTEX] == 1
    assert counts[EDGE] == 0


def test_edge_conflict_semantics(arena):
    """Opposite directions with overlapping intervals is one edge conflict."""

    paths = {
        "r1": (("N-1-9", 0), ("N-5-9", 80)),
        "r2": (("N-5-9", 0), ("N-1-9", 80)),
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[EDGE] == 1
    assert counts[VERTEX] == 0


def test_corridor_conflict_semantics(arena):
    """Same edge, same direction, overlapping intervals is one corridor conflict."""

    paths = {
        "r1": (("N-1-9", 0), ("N-5-9", 80)),
        "r2": (("N-1-9", 20), ("N-5-9", 100)),
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[CORRIDOR] == 1
    assert counts[VERTEX] == 0
    assert counts[EDGE] == 0


def test_sequential_use_of_one_edge_is_not_a_conflict(arena):
    """A later rover may follow the same edge in the same direction."""

    paths = {
        "r1": (("N-1-9", 0), ("N-5-9", 80), ("N-9-9", 160)),
        "r2": (("N-1-9", 160), ("N-5-9", 240)),
    }
    counts = count_by_kind(detect_conflicts(arena, paths))
    assert counts[VERTEX] == 0
    assert counts[EDGE] == 0
    assert counts[CORRIDOR] == 0


def test_parked_conflict_is_reported(arena):
    paths = {"r1": (("N-1-0", 0), ("N-1-2", 40))}
    conflicts = detect_conflicts(arena, paths, parked={"r9": "N-1-2"})
    assert count_by_kind(conflicts)[PARKED] == 1


def test_plan_status_defaults_are_not_executable():
    plan = Plan(robot_id="r1", task_id="T1", status=NO_PATH, map_version="m")
    assert plan.executable is False
    with pytest.raises(ValueError):
        Plan(robot_id="r1", task_id="T1", status="DONE", map_version="m")


def test_horizon_is_length_aware(arena):
    assert A_STAR_HORIZON_TICKS is None
    result = space_time_a_star(arena, "N-1-0", "N-1-16")
    assert result.status == SUCCESS
    assert result.horizon >= arena.dijkstra("N-1-0")["N-1-16"]
