"""Section 5.4: planner comparison over the same maps and scenarios."""

from planning.cbs import independent_planning
from planning.comparison import (
    GRID_CBS,
    INDEPENDENT,
    PLANNERS,
    PRIORITISED,
    TOPOMETRIC_CBS,
    run_comparison,
    run_once,
    summarise_by_planner,
    to_markdown,
)
from planning.maps import (
    TICKS_PER_CELL,
    build_grid_arena,
    build_topometric_map,
    free_cells,
    node_id_for,
)
from planning.scenarios import (
    s1_corridor_swap_with_bay,
    s6_parked_obstruction,
    s7_random_pairs,
)


def test_grid_arena_has_75_nodes():
    assert build_grid_arena().node_count == 75


def test_grid_arena_matches_the_grid_cells():
    arena = build_grid_arena()
    expected = {node_id_for(cell) for cell in free_cells()}
    assert set(arena.nodes) == expected
    assert all(edge.travel_ticks == TICKS_PER_CELL for edge in arena.edges)
    assert all(edge.cell_count == 1 for edge in arena.edges)


def test_grid_and_topometric_maps_share_node_ids():
    assert set(build_topometric_map().nodes) <= set(build_grid_arena().nodes)


def test_independent_planning_is_a_baseline_not_a_safe_plan():
    arena = build_topometric_map()
    scenario = s1_corridor_swap_with_bay()
    result = independent_planning(arena, scenario.agents)
    assert result.status == "SUCCESS"
    assert result.plans
    assert result.conflicts


def test_topometric_cbs_resolves_the_swap():
    run = run_once(s1_corridor_swap_with_bay(), TOPOMETRIC_CBS, time_limit_s=30)
    assert run["planning_success"] is True
    assert run["conflict_free"] is True
    assert run["success"] is True
    assert run["reason"] == ""


def test_comparison_separates_routes_found_from_safe_plans():
    run = run_once(s1_corridor_swap_with_bay(), INDEPENDENT)
    assert run["planning_success"] is True
    assert run["success"] is False
    assert "conflict" in run["reason"]


def test_every_planner_reports_the_required_metrics():
    run = run_once(s6_parked_obstruction(), GRID_CBS, time_limit_s=30)
    for key in (
        "planner",
        "map",
        "status",
        "success",
        "solve_time_s",
        "expansions",
        "conflicts",
        "path_cost_ticks",
        "makespan_ticks",
        "fallback_used",
        "reason",
    ):
        assert key in run


def test_comparison_uses_one_instance_for_every_planner():
    comparison = run_comparison(
        scenarios=[s7_random_pairs(4)],
        repeats=1,
        time_limit_s=30,
        verbose=False,
    )
    runs = comparison["runs"]
    assert len(runs) == len(PLANNERS)
    assert {run["planner"] for run in runs} == set(PLANNERS)
    assert len({(run["seed"], run["robots"], run["scenario_id"]) for run in runs}) == 1
    assert {row["label"] for row in comparison["summary"]} == {"S7"}


def test_planner_totals_cover_every_planner():
    comparison = run_comparison(
        scenarios=[s6_parked_obstruction()],
        repeats=1,
        time_limit_s=30,
        verbose=False,
    )
    totals = summarise_by_planner(comparison["runs"])
    assert [row["planner"] for row in totals] == list(PLANNERS)
    for row in totals:
        assert 0.0 <= row["success_rate"] <= 1.0
        assert row["runs"] == 1


def test_markdown_lists_all_planners_and_sections():
    comparison = run_comparison(
        scenarios=[s6_parked_obstruction()],
        repeats=1,
        time_limit_s=30,
        verbose=False,
    )
    markdown = to_markdown(comparison)
    assert "planner comparison" in markdown
    assert "Per-scenario results" in markdown
    assert "Planner totals" in markdown
    for planner in PLANNERS:
        assert planner in markdown


def test_prioritised_and_cbs_are_named_separately():
    assert PRIORITISED != TOPOMETRIC_CBS != GRID_CBS
    assert len({PRIORITISED, TOPOMETRIC_CBS, GRID_CBS, INDEPENDENT}) == 4
