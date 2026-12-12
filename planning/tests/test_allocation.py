"""Section 5.2: Hungarian task allocation tests."""

import random

import pytest

from planning.allocation import (
    BATTERY_PENALTY_TICKS,
    REASON_MOVE_LIMIT,
    reallocation_moves,
    recompute_on_completion,
    INFEASIBLE_COST,
    INVALID_INPUT,
    LOW_BATTERY_PERCENT,
    PRIORITY_DISCOUNT_TICKS,
    SUCCESS,
    Task,
    allocate,
    brute_force_optimal_cost,
    cost_breakdown,
    priority_discount_ticks,
    task_cost,
)
from planning.maps import DWELL_TICKS, build_topometric_map


@pytest.fixture(scope="module")
def arena():
    return build_topometric_map()


def test_cost_is_dijkstra_travel_time_plus_dwell(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    expected = (
        arena.dijkstra("N-1-0")["N-1-2"]
        + arena.dijkstra("N-1-2")["N-5-7"]
        + DWELL_TICKS
    )
    assert task_cost(arena, "N-1-0", task) == expected


def test_cost_is_ticks_not_metres(arena):
    task = Task("T1", "N-1-2", "N-1-6")
    cost = task_cost(arena, "N-1-2", task)
    assert cost == 4 * 20 + DWELL_TICKS


def test_hungarian_matches_brute_force_on_small_cases(arena):
    rng = random.Random(7)
    nodes = [n for n in arena.nodes if n.startswith("N-")]
    for _trial in range(10):
        rovers = {f"r{i}": rng.choice(nodes) for i in range(3)}
        tasks = [
            Task(f"T{i}", rng.choice(nodes), rng.choice(nodes)) for i in range(3)
        ]
        result = allocate(arena, rovers, tasks)
        assert result.status == SUCCESS
        optimum = brute_force_optimal_cost(arena, rovers, tasks)
        assert result.total_cost_ticks == optimum


def test_more_tasks_than_rovers_leaves_tasks_unassigned(arena):
    rovers = {"r1": "N-1-0"}
    tasks = [
        Task("T1", "N-1-2", "N-5-7"),
        Task("T2", "N-9-4", "N-9-10"),
    ]
    result = allocate(arena, rovers, tasks)
    assert len(result.assignments) == 1
    assert len(result.unassigned_tasks) == 1
    assert result.status != SUCCESS


def test_no_rovers_is_invalid_input(arena):
    result = allocate(arena, {}, [Task("T1", "N-1-2", "N-5-7")])
    assert result.status == INVALID_INPUT
    assert result.unassigned_tasks == ["T1"]


def test_unknown_node_is_invalid_input(arena):
    result = allocate(arena, {"r1": "N-1-0"}, [Task("T1", "N-99-99", "N-5-7")])
    assert result.status == INVALID_INPUT
    assert "unknown node" in result.reason


def test_unknown_rover_node_is_invalid_input(arena):
    result = allocate(arena, {"r1": "N-99-0"}, [Task("T1", "N-1-2", "N-5-7")])
    assert result.status == INVALID_INPUT


def test_infeasible_cost_is_large_and_never_assigned(arena):
    assert INFEASIBLE_COST > 10 ** 6
    # A rover that cannot reach the task must not be assigned at a fake cost.
    result = allocate(arena, {"r1": "N-1-0"}, [Task("T1", "N-99-1", "N-1-2")])
    assert result.assignments == []


def test_assignment_records_reason_and_cost(arena):
    result = allocate(arena, {"r1": "N-1-0"}, [Task("T1", "N-1-2", "N-5-7")])
    assignment = result.assignments[0]
    payload = assignment.as_dict()
    assert payload["robot_id"] == "r1"
    assert payload["task_id"] == "T1"
    assert payload["cost_ticks"] > 0
    assert "dwell" in payload["reason"]


def test_task_has_no_cost_fields(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    assert set(task.as_dict()) == {
        "task_id", "pickup_node", "dropoff_node", "priority"
    }


# -- battery term (stated default, pending Team A A-5.2-1) ------------------

def test_default_cost_has_no_battery_or_priority_term(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    terms = cost_breakdown(arena, "N-1-0", task)
    assert terms["battery_penalty_ticks"] == 0
    assert terms["priority_discount_ticks"] == 0
    assert terms["battery_after_percent"] is None
    assert terms["cost_ticks"] == terms["base_ticks"]


def test_low_battery_adds_a_penalty(arena):
    task = Task("T1", "N-1-0", "N-1-16")
    healthy = cost_breakdown(arena, "N-1-0", task, battery_percent=100.0)
    weak = cost_breakdown(arena, "N-1-0", task, battery_percent=45.0)
    assert healthy["battery_penalty_ticks"] == 0
    assert weak["battery_after_percent"] < LOW_BATTERY_PERCENT
    assert 0 < weak["battery_penalty_ticks"] <= BATTERY_PENALTY_TICKS
    assert weak["cost_ticks"] > healthy["cost_ticks"]
    assert weak["base_ticks"] == healthy["base_ticks"]


def test_battery_penalty_is_capped(arena):
    from planning.allocation import battery_penalty_ticks

    assert battery_penalty_ticks(100.0) == 0
    assert battery_penalty_ticks(LOW_BATTERY_PERCENT) == 0
    assert battery_penalty_ticks(10.0) == BATTERY_PENALTY_TICKS
    assert battery_penalty_ticks(5.0) == BATTERY_PENALTY_TICKS


def test_battery_below_reserve_is_infeasible(arena):
    task = Task("T1", "N-1-0", "N-1-16")
    assert task_cost(arena, "N-1-0", task, battery_percent=11.0) == INFEASIBLE_COST
    result = allocate(
        arena, {"r1": "N-1-0"}, [task], battery_percent={"r1": 11.0}
    )
    assert result.assignments == []
    assert result.unassigned_tasks == ["T1"]


def test_battery_must_be_in_range(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    for value in (-1.0, 101.0, None):
        result = allocate(
            arena, {"r1": "N-1-0"}, [task], battery_percent={"r1": value}
        )
        assert result.status == INVALID_INPUT
    unknown = allocate(
        arena, {"r1": "N-1-0"}, [task], battery_percent={"r9": 50.0}
    )
    assert unknown.status == INVALID_INPUT


def test_battery_after_is_recorded_on_the_assignment(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    result = allocate(
        arena, {"r1": "N-1-0"}, [task], battery_percent={"r1": 80.0}
    )
    payload = result.assignments[0].as_dict()
    assert payload["battery_after_percent"] < 80.0
    assert payload["base_ticks"] > 0
    assert payload["cost_ticks"] == payload["base_ticks"] + payload["battery_penalty_ticks"]


def test_hungarian_with_batteries_matches_brute_force(arena):
    rng = random.Random(11)
    nodes = list(arena.nodes)
    for _trial in range(5):
        rovers = {f"r{i}": rng.choice(nodes) for i in range(3)}
        tasks = [Task(f"T{i}", rng.choice(nodes), rng.choice(nodes)) for i in range(3)]
        batteries = {robot: rng.uniform(30.0, 100.0) for robot in rovers}
        result = allocate(
            arena, rovers, tasks, battery_percent=batteries
        )
        optimum = brute_force_optimal_cost(
            arena, rovers, tasks, battery_percent=batteries
        )
        assert result.total_cost_ticks == optimum


# -- priority term (stated default, pending Team A A-5.2-2) ----------------

def test_priority_discount_is_capped(arena):
    assert priority_discount_ticks(0) == 0
    assert priority_discount_ticks(-2) == 0
    assert priority_discount_ticks(3) == 3 * PRIORITY_DISCOUNT_TICKS
    assert priority_discount_ticks(99) == 3 * PRIORITY_DISCOUNT_TICKS


def test_priority_decides_which_task_gets_the_last_rover(arena):
    low = Task("T-low", "N-1-6", "N-1-2", priority=0)
    high = Task("T-high", "N-1-11", "N-1-16", priority=3)
    low_terms = cost_breakdown(arena, "N-1-9", low)
    high_terms = cost_breakdown(arena, "N-1-9", high)
    assert low_terms["base_ticks"] == high_terms["base_ticks"]
    assert high_terms["cost_ticks"] == low_terms["cost_ticks"] - 3 * PRIORITY_DISCOUNT_TICKS

    result = allocate(arena, {"r1": "N-1-9"}, [low, high])
    assert [a.task_id for a in result.assignments] == ["T-high"]
    assert result.unassigned_tasks == ["T-low"]


def test_priority_never_makes_a_cost_negative(arena):
    short = Task("T1", "N-1-2", "N-1-2", priority=3)
    terms = cost_breakdown(arena, "N-1-0", short, battery_percent=100.0)
    assert terms["cost_ticks"] == 0


# -- re-allocation (stated default, pending Team A A-5.2-3) ----------------

def test_faulted_rover_task_moves_to_a_free_rover(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    result = reallocation_moves(
        arena,
        task_owners={"T1": "r1"},
        rover_start_nodes={"r1": "N-1-0", "r2": "N-9-4"},
        tasks=[task],
        faulted={"r1"},
    )
    assert result.complete
    assert len(result.moves) == 1
    move = result.moves[0]
    assert (move.task_id, move.from_robot, move.to_robot) == ("T1", "r1", "r2")
    assert move.reason == "owner faulted"
    assert move.cost_ticks > 0


def test_no_fault_means_no_move(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    result = reallocation_moves(
        arena,
        task_owners={"T1": "r1"},
        rover_start_nodes={"r1": "N-1-0", "r2": "N-9-4"},
        tasks=[task],
    )
    assert result.moves == []
    assert result.unassigned_tasks == []


def test_move_limit_stops_a_task_from_bouncing(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    result = reallocation_moves(
        arena,
        task_owners={"T1": "r1"},
        rover_start_nodes={"r1": "N-1-0", "r2": "N-9-4"},
        tasks=[task],
        faulted={"r1"},
        moves_by_task={"T1": 2},
    )
    assert result.moves == []
    assert result.unassigned_tasks == ["T1"]
    assert REASON_MOVE_LIMIT in result.reason


def test_no_free_rover_reports_the_task(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    result = reallocation_moves(
        arena,
        task_owners={"T1": "r1"},
        rover_start_nodes={"r1": "N-1-0"},
        tasks=[task],
        faulted={"r1"},
    )
    assert result.moves == []
    assert result.unassigned_tasks == ["T1"]
    assert "no free rover" in result.reason


def test_recompute_on_completion_keeps_busy_owners_without_churn(arena):
    """A finished task frees its rover, but no busy owner loses its task."""

    tasks = {
        "T1": Task("T1", "N-1-2", "N-1-6"),
        "T2": Task("T2", "N-1-2", "N-1-16"),
        "T3": Task("T3", "N-5-9", "N-5-7"),
        "T4": Task("T4", "N-9-4", "N-9-10"),
    }
    rovers = {"r1": "N-1-2", "r2": "N-9-4", "r3": "N-5-9"}
    owners = {"T1": "r1", "T2": "r2", "T3": "r3"}

    # A full Hungarian recompute would move T2 to r1, which waits next to it.
    naive = allocate(
        arena, rovers, [tasks["T2"], tasks["T3"], tasks["T4"]]
    )
    naive_owners = {a.task_id: a.robot_id for a in naive.assignments}
    assert naive_owners["T2"] == "r1"

    # T1 completes, so it is no longer in the remaining list.
    result = recompute_on_completion(
        arena,
        task_owners=owners,
        rover_start_nodes=rovers,
        remaining_tasks=[tasks["T2"], tasks["T3"], tasks["T4"]],
    )

    assert result.complete
    assert result.churn == []
    assert result.kept == {"T2": "r2", "T3": "r3"}
    assert [(m.task_id, m.from_robot, m.to_robot) for m in result.moves] == [
        ("T4", "", "r1")
    ]
    assert result.moves[0].reason == "assigned when a task completed"
    assert result.idle_robots == []


def test_recompute_on_completion_leaves_a_free_rover_idle(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    task_two = Task("T2", "N-9-4", "N-9-10")
    result = recompute_on_completion(
        arena,
        task_owners={"T1": "r1", "T2": "r2"},
        rover_start_nodes={"r1": "N-1-0", "r2": "N-9-4"},
        remaining_tasks=[task_two],
    )
    assert result.kept == {"T2": "r2"}
    assert result.moves == []
    assert result.idle_robots == ["r1"]


def test_free_rover_with_low_battery_cannot_take_a_long_task(arena):
    task = Task("T1", "N-1-0", "N-1-16")
    result = reallocation_moves(
        arena,
        task_owners={"T1": "r1"},
        rover_start_nodes={"r1": "N-1-0", "r2": "N-1-16"},
        tasks=[task],
        battery_percent={"r2": 11.0},
        faulted={"r1"},
    )
    assert result.moves == []
    assert result.unassigned_tasks == ["T1"]
