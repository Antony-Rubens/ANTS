"""Section 5.4: benchmark summary grouping tests."""

from planning.benchmark import summarise


def _run(scenario_id, robots, status="SUCCESS", reason="", fallback=False, nodes=10, ticks=100):
    return {
        "scenario_id": scenario_id,
        "title": f"{scenario_id} test",
        "seed": 0,
        "robots": robots,
        "simulation_only": True,
        "status": status,
        "planner": "cbs",
        "fallback_used": fallback,
        "solve_time_s": 0.01,
        "cbs_expansions": 10,
        "cbs_generated_nodes": nodes,
        "conflicts_total": 0,
        "conflicts": {},
        "path_cost_ticks": 100,
        "makespan_ticks": ticks,
        "makespan_estimated_s": ticks / 10.0,
        "reason": reason,
    }


def test_s8_rows_are_split_per_robot_count():
    runs = [_run("S1", 2), _run("S8", 3), _run("S8", 8, status="TIMEOUT", reason="limit")]
    summary = summarise(runs)
    labels = {row["label"]: row for row in summary}
    assert set(labels) == {"S1", "S8-3", "S8-8"}
    assert labels["S8-3"]["success_rate"] == 1.0
    assert labels["S8-8"]["success_rate"] == 0.0
    assert labels["S8-8"]["robots"] == 8
    assert labels["S8-3"]["runs"] == 1
