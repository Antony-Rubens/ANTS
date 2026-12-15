"""Section 5.2: Hungarian task allocation tests."""

import random

import pytest

from planning.allocation import (
    REASON_MOVE_LIMIT,
    reallocation_moves,
    INFEASIBLE_COST,
    INVALID_INPUT,
    SUCCESS,
    Task,
    allocate,
    brute_force_optimal_cost,
    cost_breakdown,
    recompute_on_completion,
    task_cost,
)
from planning.maps import DWELL_TICKS, TICKS_PER_CELL, build_topometric_map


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
    assert cost == 4 * TICKS_PER_CELL + DWELL_TICKS


def test_cost_has_no_extra_terms(arena):
    """The plan cost is travel plus dwell. Battery and priority are not used."""

    task = Task("T1", "N-1-2", "N-5-7")
    terms = cost_breakdown(arena, "N-1-0", task)
    assert set(terms) == {"base_ticks", "travel_ticks", "cost_ticks", "feasible"}
    assert terms["cost_ticks"] == terms["base_ticks"]


def test_priority_is_recorded_but_does_not_change_the_cost(arena):
    low = Task("T-low", "N-1-6", "N-1-2", priority=0)
    high = Task("T-high", "N-1-11", "N-1-16", priority=3)
    low_terms = cost_breakdown(arena, "N-1-9", low)
    high_terms = cost_breakdown(arena, "N-1-9", high)
    assert low_terms["cost_ticks"] == high_terms["cost_ticks"]
    assert high.as_dict()["priority"] == 3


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
    assert payload["cost_ticks"] == payload["base_ticks"]
    assert "dwell" in payload["reason"]


def test_task_has_no_cost_fields(arena):
    task = Task("T1", "N-1-2", "N-5-7")
    assert set(task.as_dict()) == {
        "task_id", "pickup_node", "dropoff_node", "priority"
    }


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
