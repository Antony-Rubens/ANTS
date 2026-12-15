"""Section 5.4: scenario definitions and benchmark metrics."""

import pytest

from planning.benchmark import (
    percentile,
    run_scenario_once,
    summarise,
    to_markdown,
    wilson_interval,
)
from planning.maps import TICKS_PER_CELL
from planning.scenarios import (
    all_scenarios,
    s1_corridor_swap_with_bay,
    s2_swap_without_bay,
    s3_intersection,
    s5_station_congestion,
    s6_parked_obstruction,
    s7_random_pairs,
    s8_scale,
)


def test_all_eight_scenario_ids_exist():
    scenarios = all_scenarios(seeds=(0, 1), scale=(3, 4))
    ids = {scenario.scenario_id for scenario in scenarios}
    assert ids == {"S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8"}


def test_scenarios_are_reproducible_with_a_seed():
    first = s7_random_pairs(3)
    second = s7_random_pairs(3)
    assert first.agents == second.agents
    assert [t.task_id for t in first.tasks] == [t.task_id for t in second.tasks]
    assert first.agents != s7_random_pairs(4).agents


def test_scenario_agents_are_well_formed():
    for scenario in all_scenarios(seeds=(0,), scale=(3,)):
        for robot_id, spec in scenario.agents.items():
            assert spec["start"] != spec["goal"]
            assert set(spec) == {"start", "goal", "task_id"}
            assert robot_id


def test_s1_succeeds_through_the_bay_loop():
    run = run_scenario_once(s1_corridor_swap_with_bay(), time_limit_s=30)
    assert run["status"] == "SUCCESS"
    assert run["cbs_expansions"] > 0


def test_s2_is_feasible_only_by_retreating_or_serialising():
    run = run_scenario_once(s2_swap_without_bay(), time_limit_s=30)
    assert run["status"] in {"SUCCESS", "NO_PATH", "TIMEOUT"}
    if run["status"] == "SUCCESS":
        assert run["makespan_ticks"] > 3 * TICKS_PER_CELL


def test_s5_never_stacks_two_rovers_on_the_station():
    run = run_scenario_once(s5_station_congestion(), time_limit_s=30)
    assert run["status"] == "SUCCESS"
    assert run["conflicts"]["VERTEX"] == 0


def test_s6_avoids_the_parked_rover():
    run = run_scenario_once(s6_parked_obstruction(), time_limit_s=30)
    assert run["status"] == "SUCCESS"
    assert run["path_cost_ticks"] > 0


def test_s8_is_marked_simulation_only():
    assert s8_scale(6).simulation_only is True
    assert s3_intersection().simulation_only is False


def test_run_scenario_reports_all_required_metrics():
    run = run_scenario_once(s6_parked_obstruction(), time_limit_s=30)
    for key in (
        "status",
        "planner",
        "solve_time_s",
        "cbs_expansions",
        "conflicts",
        "path_cost_ticks",
        "makespan_ticks",
        "makespan_estimated_s",
        "fallback_used",
        "reason",
    ):
        assert key in run


def test_percentile_and_wilson_interval():
    assert percentile([], 0.5) is None
    assert percentile([1, 2, 3, 4], 0.5) == 2
    assert percentile([1, 2, 3, 4], 1.0) == 4
    low, high = wilson_interval(0, 10)
    assert 0.0 <= low <= high <= 1.0
    low, high = wilson_interval(10, 10)
    assert high == 1.0
    assert wilson_interval(0, 0) is None


def test_summary_and_markdown_are_generated():
    runs = [
        run_scenario_once(s6_parked_obstruction(), time_limit_s=30),
        run_scenario_once(s2_swap_without_bay(), time_limit_s=30),
    ]
    summary = summarise(runs)
    assert {row["scenario_id"] for row in summary} == {"S2", "S6"}
    for row in summary:
        assert 0.0 <= row["success_rate"] <= 1.0
        assert row["runs"] == 1

    markdown = to_markdown(
        {
            "arena": {
                "map_version": "ants-arena-v1",
                "grid_nodes": 75,
                "grid_obstacles": 112,
                "grid_cells_total": 187,
                "topometric_nodes": 27,
                "topometric_edges": 32,
                "arena_width_m": 1.65,
                "arena_length_m": 2.55,
                "cell_pitch_m": 0.15,
                "rover_speed_m_s": 0.25,
                "ticks_per_cell": 6,
                "ticks_per_m": 40,
                "edge_travel_ticks": [6, 12],
                "one_node_per_tick": False,
            },
            "runs": runs,
            "summary": summary,
        }
    )
    assert "Scenario summary" in markdown
    assert "S6" in markdown
