"""
Section 5.4 planner comparison.

Four planners run over the same scenarios, maps, seeds and task sets:

- ``independent_a_star``: every rover plans on its own on the topometric map.
  It is the baseline and never avoids another rover.
- ``prioritised``: the bounded-time fallback, planned longest route first.
- ``topometric_cbs``: CBS with the prioritised fallback on the 27-node graph.
- ``grid_cbs``: the same CBS and fallback on the 75-cell grid graph.

A run counts as a success only when every rover has a route AND no VERTEX or
EDGE conflict remains. A run where every rover found a route but conflicts
remain is reported as a planning success with a conflict failure. That keeps
"found routes" separate from "safe plan".

Run it with:

    python -m planning.comparison --seeds 20 --repeats 5 \
        --out docs/TEAM_B_PLANNER_COMPARISON.md
"""

import argparse
import json
import math
import statistics
import time

from .benchmark import percentile, wilson_interval
from .cbs import (
    A_STAR_HORIZON_TICKS,
    CBS_NODE_LIMIT,
    OFFLINE_TIME_LIMIT_S,
    independent_planning,
    plan_multi_robot,
    prioritised_planning,
)
from .conflicts import CBS_CONFLICT_KINDS, count_by_kind
from .maps import (
    TICK_MS,
    TICKS_PER_CELL,
    build_grid_arena,
    build_topometric_map,
    verification_report,
)
from .scenarios import all_scenarios

INDEPENDENT = "independent_a_star"
PRIORITISED = "prioritised"
TOPOMETRIC_CBS = "topometric_cbs"
GRID_CBS = "grid_cbs"

PLANNERS = (INDEPENDENT, PRIORITISED, TOPOMETRIC_CBS, GRID_CBS)

# Which map each planner searches.
PLANNER_MAP = {
    INDEPENDENT: "topometric",
    PRIORITISED: "topometric",
    TOPOMETRIC_CBS: "topometric",
    GRID_CBS: "grid",
}


def _arena_for(planner):
    if PLANNER_MAP[planner] == "grid":
        return build_grid_arena()
    return build_topometric_map()


def run_once(
    scenario,
    planner,
    node_limit=CBS_NODE_LIMIT,
    time_limit_s=OFFLINE_TIME_LIMIT_S,
    horizon=A_STAR_HORIZON_TICKS,
):
    """Run one planner on one scenario instance and return its metrics."""

    if planner not in PLANNER_MAP:
        raise ValueError(f"unknown planner: {planner}")

    arena = _arena_for(planner)
    started = time.perf_counter()
    if planner == INDEPENDENT:
        result = independent_planning(
            arena, scenario.agents, horizon=horizon, parked=scenario.parked
        )
    elif planner == PRIORITISED:
        result = prioritised_planning(
            arena, scenario.agents, horizon=horizon, parked=scenario.parked
        )
    else:
        result = plan_multi_robot(
            arena,
            scenario.agents,
            node_limit=node_limit,
            time_limit_s=time_limit_s,
            horizon=horizon,
            parked=scenario.parked,
        )
    elapsed = time.perf_counter() - started

    conflicts = result.conflicts or []
    blocking = [c for c in conflicts if c.kind in CBS_CONFLICT_KINDS]
    plans = result.plans or {}

    planning_success = (
        result.status == "SUCCESS"
        and bool(plans)
        and all(plan.executable for plan in plans.values())
    )
    conflict_free = planning_success and not blocking
    success = planning_success and conflict_free

    if not planning_success:
        reason = result.reason or result.status
    elif conflict_free:
        reason = ""
    else:
        reason = f"{len(blocking)} unresolved vertex/edge conflicts"

    makespan_ticks = max((plan.end_tick for plan in plans.values()), default=0)
    path_cost = sum(plan.metadata.get("cost_ticks", 0) for plan in plans.values())

    return {
        "scenario_id": scenario.scenario_id,
        "title": scenario.title,
        "seed": scenario.seed,
        "robots": len(scenario.agents),
        "simulation_only": scenario.simulation_only,
        "expectation": scenario.expectation,
        "planner": planner,
        "map": PLANNER_MAP[planner],
        "status": result.status,
        "planning_success": planning_success,
        "conflict_free": conflict_free,
        "success": success,
        "reason": reason,
        "fallback_used": bool(result.fallback_used),
        "solve_time_s": elapsed,
        "expansions": result.expansions,
        "generated_nodes": result.generated_nodes,
        "conflicts_total": len(conflicts),
        "conflicts": count_by_kind(conflicts),
        "path_cost_ticks": path_cost,
        "makespan_ticks": makespan_ticks,
        "makespan_estimated_s": round(makespan_ticks * TICK_MS / 1000.0, 3),
    }


def run_comparison(
    scenarios=None,
    planners=PLANNERS,
    repeats=5,
    seeds=20,
    node_limit=CBS_NODE_LIMIT,
    time_limit_s=OFFLINE_TIME_LIMIT_S,
    verbose=True,
):
    """Run every planner on every instance of the same scenario set."""

    scenarios = list(scenarios) if scenarios is not None else all_scenarios(
        seeds=tuple(range(seeds)), scale=(3, 4, 6, 8, 10)
    )

    runs = []
    for scenario in scenarios:
        # Scaling runs are simulation-only: one repeat and a short limit, the
        # same rule as the scenario benchmark.
        repeat_count = 1 if scenario.simulation_only else max(1, repeats)
        limit = 10.0 if scenario.simulation_only else time_limit_s
        for repeat in range(repeat_count):
            for planner in planners:
                run = run_once(
                    scenario,
                    planner,
                    node_limit=node_limit,
                    time_limit_s=limit,
                )
                run["repeat"] = repeat
                runs.append(run)
        if verbose:
            statuses = {
                r["planner"]: "ok" if r["success"] else r["status"]
                for r in runs
                if r["scenario_id"] == scenario.scenario_id
                and r["seed"] == scenario.seed
                and r["repeat"] == 0
            }
            print(f"{scenario.scenario_id:3} {scenario.title[:44]:44} {statuses}")

    return {
        "arena": verification_report(),
        "grid_nodes": len(build_grid_arena().nodes),
        "planners": list(planners),
        "runs": runs,
        "summary": summarise(runs),
        "planner_totals": summarise_by_planner(runs),
    }


def summarise(runs):
    """One row per scenario robot count and planner, with the S8 split."""

    grouped = {}
    for run in runs:
        grouped.setdefault(
            (run["planner"], run["scenario_id"], run["robots"]), []
        ).append(run)

    counts_per_id = {}
    for planner, scenario_id, _robots in grouped:
        key = (planner, scenario_id)
        counts_per_id[key] = counts_per_id.get(key, 0) + 1

    summary = []
    for (planner, scenario_id, robots) in sorted(
        grouped, key=lambda k: (PLANNERS.index(k[0]), len(k[1]), k[1], k[2])
    ):
        group = grouped[(planner, scenario_id, robots)]
        label = (
            scenario_id
            if counts_per_id[(planner, scenario_id)] == 1
            else f"{scenario_id}-{robots}"
        )
        successes = [r for r in group if r["success"]]
        routes = [r for r in group if r["planning_success"]]
        solve_times = [r["solve_time_s"] for r in group]
        expansions = [r["expansions"] for r in group]
        conflicts = [r["conflicts_total"] for r in group]
        summary.append(
            {
                "planner": planner,
                "map": group[0]["map"],
                "scenario_id": scenario_id,
                "label": label,
                "title": group[0]["title"],
                "robots": robots,
                "runs": len(group),
                "success_rate": len(successes) / len(group),
                "success_rate_ci95": wilson_interval(len(successes), len(group)),
                "planning_success_rate": len(routes) / len(group),
                "solve_time_p50_s": statistics.median(solve_times),
                "solve_time_p95_s": percentile(solve_times, 0.95),
                "expansions_median": statistics.median(expansions),
                "expansions_p95": percentile(expansions, 0.95),
                "expansions_max": max(expansions),
                "conflicts_total_median": statistics.median(conflicts),
                "conflicts_by_kind_median": {
                    kind: statistics.median([r["conflicts"][kind] for r in group])
                    for kind in count_by_kind([])
                },
                "path_cost_ticks_p50": statistics.median(
                    [r["path_cost_ticks"] for r in group]
                ),
                "makespan_ticks_p50": statistics.median(
                    [r["makespan_ticks"] for r in group]
                ),
                "makespan_estimated_s_p50": statistics.median(
                    [r["makespan_estimated_s"] for r in group]
                ),
                "fallback_count": sum(1 for r in group if r["fallback_used"]),
                "failures": sorted(
                    {r["reason"] for r in group if not r["success"] and r["reason"]}
                ),
                "simulation_only": group[0]["simulation_only"],
            }
        )
    return summary


def summarise_by_planner(runs):
    """One row per planner over every instance, for the comparison headline."""

    totals = []
    for planner in PLANNERS:
        group = [r for r in runs if r["planner"] == planner]
        if not group:
            continue
        successes = [r for r in group if r["success"]]
        routes = [r for r in group if r["planning_success"]]
        solve_times = [r["solve_time_s"] for r in group]
        totals.append(
            {
                "planner": planner,
                "map": group[0]["map"],
                "runs": len(group),
                "success_rate": len(successes) / len(group),
                "success_rate_ci95": wilson_interval(len(successes), len(group)),
                "planning_success_rate": len(routes) / len(group),
                "solve_time_p50_s": statistics.median(solve_times),
                "solve_time_p95_s": percentile(solve_times, 0.95),
                "expansions_median": statistics.median([r["expansions"] for r in group]),
                "expansions_p95": percentile([r["expansions"] for r in group], 0.95),
                "conflicts_total_median": statistics.median(
                    [r["conflicts_total"] for r in group]
                ),
                "makespan_ticks_p50": statistics.median(
                    [r["makespan_ticks"] for r in group]
                ),
                "fallback_count": sum(1 for r in group if r["fallback_used"]),
            }
        )
    return totals


def _ci(interval):
    if not interval:
        return "n/a"
    return f"{interval[0]:.2f}-{interval[1]:.2f}"


def to_markdown(comparison):
    arena = comparison["arena"]
    lines = [
        "# ANTS Team B planner comparison",
        "",
        "Generated by `python -m planning.comparison`.",
        "",
        "Command:",
        "",
        "```bash",
        "python -m planning.comparison --seeds 20 --repeats 5 \\",
        "    --out docs/TEAM_B_PLANNER_COMPARISON.md",
        "```",
        "",
        "## Instance set under test",
        "",
        f"- map_version: `{arena['map_version']}`",
        f"- topometric graph: {arena['topometric_nodes']} nodes, "
        f"{arena['topometric_edges']} edges, travel ticks {arena['edge_travel_ticks']}",
        f"- grid graph: {comparison['grid_nodes']} nodes, one cell per edge ({TICKS_PER_CELL} ticks)",
        "- scenarios S1-S6 once, S7 over 20 seeds, S8 at 3/4/6/8/10 rovers",
        "- every planner gets the same start nodes, goal nodes and task set",
        "",
        "## Planners",
        "",
        "| Planner | Map | Conflict handling |",
        "| --- | --- | --- |",
        "| `independent_a_star` | topometric | none: each rover plans alone |",
        "| `prioritised` | topometric | order by longest route first |",
        "| `topometric_cbs` | topometric | CBS, then prioritised fallback |",
        "| `grid_cbs` | grid | CBS, then prioritised fallback |",
        "",
        "A run counts as a success only when every rover has a route AND no "
        "vertex or edge conflict remains. `Routes found` counts runs where all "
        "rovers got a route, even if conflicts remain.",
        "",
        "## Per-scenario results",
        "",
        "| Planner | Scenario | Robots | Runs | Success | 95% CI | Routes found "
        "| p50 s | p95 s | Expansions med/p95/max | Conflicts med | Cost ticks "
        "(p50) | Makespan ticks (p50) | Fallbacks |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]

    for row in comparison["summary"]:
        lines.append(
            "| {planner} | {label} | {robots} | {runs} | {rate:.2f} | {ci} | "
            "{routes:.2f} | {p50:.4f} | {p95:.4f} | {exp} | {conf} | {cost} | "
            "{makespan} | {fb} |".format(
                planner=row["planner"],
                label=row["label"],
                robots=row["robots"],
                runs=row["runs"],
                rate=row["success_rate"],
                ci=_ci(row["success_rate_ci95"]),
                routes=row["planning_success_rate"],
                p50=row["solve_time_p50_s"],
                p95=row["solve_time_p95_s"],
                exp=(
                    f"{row['expansions_median']}/{row['expansions_p95']}/"
                    f"{row['expansions_max']}"
                ),
                conf=row["conflicts_total_median"],
                cost=row["path_cost_ticks_p50"],
                makespan=row["makespan_ticks_p50"],
                fb=row["fallback_count"],
            )
        )

    lines.extend(
        [
            "",
            "## Planner totals",
            "",
            "| Planner | Map | Runs | Success | 95% CI | Routes found | p50 s "
            "| p95 s | Expansions med/p95 | Conflicts med | Makespan ticks (p50) "
            "| Fallbacks |",
            "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
        ]
    )
    for row in comparison["planner_totals"]:
        lines.append(
            "| {planner} | {map} | {runs} | {rate:.2f} | {ci} | {routes:.2f} | "
            "{p50:.4f} | {p95:.4f} | {exp} | {conf} | {makespan} | {fb} |".format(
                planner=row["planner"],
                map=row["map"],
                runs=row["runs"],
                rate=row["success_rate"],
                ci=_ci(row["success_rate_ci95"]),
                routes=row["planning_success_rate"],
                p50=row["solve_time_p50_s"],
                p95=row["solve_time_p95_s"],
                exp=f"{row['expansions_median']}/{row['expansions_p95']}",
                conf=row["conflicts_total_median"],
                makespan=row["makespan_ticks_p50"],
                fb=row["fallback_count"],
            )
        )

    failures = [row for row in comparison["summary"] if row["failures"]]
    if failures:
        lines.extend(["", "## Failure reasons", ""])
        for row in failures:
            for reason in row["failures"]:
                lines.append(f"- {row['planner']} / {row['label']}: {reason}")

    lines.extend(
        [
            "",
            "## Reading these numbers",
            "",
            "- Every run is Python simulation (L2). No physical rover or HIL run is included.",
            "- Solve time is measured on the machine that ran the comparison, so treat absolute values as relative.",
            "- Makespan seconds are an estimate: ticks x 100 ms, not a measured rover runtime.",
            "- `independent_a_star` is a baseline. It never resolves a conflict, so its success rate only shows how often uncoordinated routes happen to be conflict-free.",
            "- `independent_a_star` also reports the shortest makespan, because it never waits for another rover. That schedule is not achievable on the floor.",
            "- The grid graph uses one node per cell, so the same task covers more nodes and more search work than on the topometric graph. That difference is part of the comparison, not a defect.",
            "- S2 has no passing bay and is expected to be infeasible. A NO_PATH result there is the correct answer, not a planner failure.",
            "- Corridor conflicts are reported for the reservation layer; CBS resolves only vertex and edge conflicts.",
        ]
    )
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Compare ANTS planners on the same scenarios and maps"
    )
    parser.add_argument("--seeds", type=int, default=20, help="S7 random seeds (default 20)")
    parser.add_argument("--repeats", type=int, default=5, help="repeats per scenario (default 5)")
    parser.add_argument("--node-limit", type=int, default=CBS_NODE_LIMIT)
    parser.add_argument(
        "--time-limit",
        type=float,
        default=OFFLINE_TIME_LIMIT_S,
        help="per-instance planning limit in seconds (default 60)",
    )
    parser.add_argument(
        "--planners",
        default=",".join(PLANNERS),
        help="comma-separated planner names (default all four)",
    )
    parser.add_argument("--out", default="", help="write the markdown report to this path")
    parser.add_argument("--json", default="", help="write raw results to this JSON path")
    args = parser.parse_args(argv)

    planners = tuple(name.strip() for name in args.planners.split(",") if name.strip())
    for planner in planners:
        if planner not in PLANNER_MAP:
            parser.error(f"unknown planner: {planner}")

    comparison = run_comparison(
        planners=planners,
        repeats=args.repeats,
        seeds=args.seeds,
        node_limit=args.node_limit,
        time_limit_s=args.time_limit,
    )
    report = to_markdown(comparison)
    print()
    print(report)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(report)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(comparison, handle, indent=2)
    return comparison


if __name__ == "__main__":
    main()
