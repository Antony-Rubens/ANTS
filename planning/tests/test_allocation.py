"""Section 5.2: Hungarian task allocation tests."""

import random

import pytest

from planning.allocation import (
    INFEASIBLE_COST,
    INVALID_INPUT,
    SUCCESS,
    Task,
    allocate,
    brute_force_optimal_cost,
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


def test_task_has_no_battery_cost(arena):
    """The documented cost has no battery term; this test guards the claim."""

    task = Task("T1", "N-1-2", "N-5-7")
    assert set(task.as_dict()) == {"task_id", "pickup_node", "dropoff_node", "priority"}
