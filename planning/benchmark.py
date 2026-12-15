"""
Reproducible benchmark runner for the S1-S8 scenarios.

Metrics are the ones the project plan asks for: success rate, p50/p95 solve
time, CBS expansions (median/p95/max), counted conflicts by kind, path cost,
makespan in ticks and estimated seconds, timeout/fallback counts and failure
reasons. Wilson confidence intervals are used for success rates.

Run it with:

    python -m planning.benchmark --seeds 20 --repeats 5
"""

import argparse
import json
import math
import os
import statistics
import time

from .cbs import (
    A_STAR_HORIZON_TICKS,
    CBS_NODE_LIMIT,
    OFFLINE_TIME_LIMIT_S,
    plan_multi_robot,
)
from .conflicts import count_by_kind
from .maps import TICK_MS, build_topometric_map, verification_report
from .scenarios import all_scenarios


def percentile(values, fraction):
    """Nearest-rank percentile so small samples stay reproducible."""

    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    index = max(0, min(len(ordered) - 1, math.ceil(fraction * len(ordered)) - 1))
    return ordered[index]


def wilson_interval(successes, total, z=1.96):
    """Wilson score interval for a success rate; None when total is zero."""

    if total == 0:
        return None
    p = successes / total
    denominator = 1 + z * z / total
    centre = (p + z * z / (2 * total)) / denominator
    margin = z * math.sqrt((p * (1 - p) + z * z / (4 * total)) / total) / denominator
    return (max(0.0, centre - margin), min(1.0, centre + margin))


def run_scenario_once(scenario, node_limit=CBS_NODE_LIMIT, time_limit_s=OFFLINE_TIME_LIMIT_S):
    arena = build_topometric_map()
    started = time.perf_counter()
    result = plan_multi_robot(
        arena,
        scenario.agents,
        node_limit=node_limit,
        time_limit_s=time_limit_s,
        horizon=A_STAR_HORIZON_TICKS,
        parked=scenario.parked,
    )
    elapsed = time.perf_counter() - started

    makespan_ticks = max((plan.end_tick for plan in result.plans.values()), default=0)
    path_cost = sum(plan.metadata.get("cost_ticks", 0) for plan in result.plans.values())
    conflicts = result.conflicts or []
    planner = "none"
    if result.plans:
        planner = next(iter(result.plans.values())).metadata.get("planner", "none")

    return {
        "scenario_id": scenario.scenario_id,
        "title": scenario.title,
        "seed": scenario.seed,
        "robots": len(scenario.agents),
        "simulation_only": scenario.simulation_only,
        "status": result.status,
        "planner": planner,
        "fallback_used": bool(result.fallback_used),
        "solve_time_s": elapsed,
        "cbs_expansions": result.expansions,
        "cbs_generated_nodes": result.generated_nodes,
        "conflicts_total": len(conflicts),
        "conflicts": count_by_kind(conflicts),
        "path_cost_ticks": path_cost,
        "makespan_ticks": makespan_ticks,
        "makespan_estimated_s": round(makespan_ticks * TICK_MS / 1000.0, 3),
        "reason": result.reason,
    }


def run_benchmark(
    scenarios=None,
    repeats=5,
    node_limit=CBS_NODE_LIMIT,
    seeds=20,
    time_limit_s=OFFLINE_TIME_LIMIT_S,
    verbose=True,
):
    arena_checks = verification_report()
    scenarios = list(scenarios) if scenarios is not None else all_scenarios(
        seeds=tuple(range(seeds)), scale=(3, 4, 6, 8, 10)
    )

    runs = []
    for scenario in scenarios:
        # Scaling runs are simulation-only and get one repeat plus a short
        # per-instance limit so a timeout cannot stall the whole sweep.
        repeat_count = 1 if scenario.simulation_only else max(1, repeats)
        limit = 10.0 if scenario.simulation_only else time_limit_s
        for repeat in range(repeat_count):
            run = run_scenario_once(
                scenario, node_limit=node_limit, time_limit_s=limit
            )
            run["repeat"] = repeat
            runs.append(run)
        if verbose:
            statuses = {r["status"] for r in runs if r["scenario_id"] == scenario.scenario_id}
            print(f"{scenario.scenario_id:4} {scenario.title[:48]:48} {','.join(sorted(statuses))}")

    return {"arena": arena_checks, "runs": runs, "summary": summarise(runs)}


def summarise(runs):
    # S8 is run at several robot counts. One row per count keeps a timeout at
    # 8 rovers from hiding inside a "3 robots" label.
    by_scenario = {}
    for run in runs:
        by_scenario.setdefault((run["scenario_id"], run["robots"]), []).append(run)

    counts_per_id = {}
    for scenario_id, _robots in by_scenario:
        counts_per_id[scenario_id] = counts_per_id.get(scenario_id, 0) + 1

    summary = []
    for key in sorted(by_scenario, key=lambda k: (len(k[0]), k[0], k[1])):
        scenario_id, robots = key
        group = by_scenario[key]
        label = scenario_id if counts_per_id[scenario_id] == 1 else f"{scenario_id}-{robots}"
        successes = [r for r in group if r["status"] == "SUCCESS"]
        interval = wilson_interval(len(successes), len(group))
        solve_times = [r["solve_time_s"] for r in group]
        expansions = [r["cbs_expansions"] for r in group]
        summary.append(
            {
                "scenario_id": scenario_id,
                "label": label,
                "title": group[0]["title"],
                "robots": group[0]["robots"],
                "runs": len(group),
                "success_rate": len(successes) / len(group),
                "success_rate_ci95": interval,
                "solve_time_p50_s": statistics.median(solve_times),
                "solve_time_p95_s": percentile(solve_times, 0.95),
                "expansions_median": statistics.median(expansions),
                "expansions_p95": percentile(expansions, 0.95),
                "expansions_max": max(expansions),
                "fallback_count": sum(1 for r in group if r["fallback_used"]),
                "timeout_count": sum(1 for r in group if r["status"] == "TIMEOUT"),
                "makespan_ticks_p50": statistics.median([r["makespan_ticks"] for r in group]),
                "makespan_estimated_s_p50": statistics.median(
                    [r["makespan_estimated_s"] for r in group]
                ),
                "path_cost_ticks_p50": statistics.median([r["path_cost_ticks"] for r in group]),
                "failures": sorted({r["reason"] for r in group if r["status"] != "SUCCESS"}),
                "simulation_only": group[0]["simulation_only"],
            }
        )
    return summary


def to_markdown(benchmark):
    arena = benchmark["arena"]
    lines = [
        "# ANTS Team B benchmark results",
        "",
        "Generated by `python -m planning.benchmark`.",
        "",
        "## Map facts under test",
        "",
        f"- map_version: `{arena['map_version']}`",
        f"- arena: {arena['arena_width_m']} m x {arena['arena_length_m']} m, {arena['cell_pitch_m']} m cells",
        f"- rover speed: {arena['rover_speed_m_s']} m/s, {arena['ticks_per_cell']} ticks per cell, {arena['ticks_per_m']} ticks per metre",
        f"- grid nodes: {arena['grid_nodes']} (obstacles {arena['grid_obstacles']} of {arena['grid_cells_total']} cells)",
        f"- topometric nodes/edges: {arena['topometric_nodes']} / {arena['topometric_edges']}",
        f"- edge travel times in ticks: {arena['edge_travel_ticks']} (one node per tick: {arena['one_node_per_tick']})",
        "",
        "## Scenario summary",
        "",
        "| Scenario | Robots | Runs | Success | 95% CI | p50 solve s | p95 solve s | Expansions med/p95/max | Fallbacks | Timeouts | Makespan ticks (p50) | Est. s (p50) |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in benchmark["summary"]:
        interval = row["success_rate_ci95"]
        ci = f"{interval[0]:.2f}-{interval[1]:.2f}" if interval else "n/a"
        expansions = f"{row['expansions_median']}/{row['expansions_p95']}/{row['expansions_max']}"
        lines.append(
            "| {id} | {robots} | {runs} | {rate:.2f} | {ci} | {p50:.4f} | {p95:.4f} | {exp} | {fb} | {to} | {mk} | {mk_s:.2f} |".format(
                id=row["label"],
                robots=row["robots"],
                runs=row["runs"],
                rate=row["success_rate"],
                ci=ci,
                p50=row["solve_time_p50_s"],
                p95=row["solve_time_p95_s"],
                exp=expansions,
                fb=row["fallback_count"],
                to=row["timeout_count"],
                mk=row["makespan_ticks_p50"],
                mk_s=row["makespan_estimated_s_p50"],
            )
        )

    failures = [row for row in benchmark["summary"] if row["failures"]]
    if failures:
        lines.extend(["", "## Failure reasons", ""])
        for row in failures:
            for reason in row["failures"]:
                lines.append(f"- {row['label']}: {reason}")

    lines.extend(
        [
            "",
            "## Reading these numbers",
            "",
            "- Every scenario runs in Python simulation (L2). No physical rover or HIL run is included.",
            "- Solve time is measured on the machine that ran the benchmark, so treat absolute values as relative.",
            "- Makespan seconds are an estimate: ticks x 100 ms, not a measured rover runtime.",
            "- Corridor conflicts are reported for the reservation layer; CBS resolves only vertex and edge conflicts.",
        ]
    )
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description="Run ANTS Team B scenario benchmarks")
    parser.add_argument("--seeds", type=int, default=20, help="S7 random seeds (default 20)")
    parser.add_argument("--repeats", type=int, default=5, help="repeats per scenario (default 5)")
    parser.add_argument("--node-limit", type=int, default=CBS_NODE_LIMIT)
    parser.add_argument(
        "--time-limit",
        type=float,
        default=OFFLINE_TIME_LIMIT_S,
        help="per-instance planning limit in seconds (default 60)",
    )
    parser.add_argument("--out", default="", help="write the markdown report to this path")
    parser.add_argument("--json", default="", help="write raw results to this JSON path")
    args = parser.parse_args(argv)

    benchmark = run_benchmark(
        repeats=args.repeats,
        node_limit=args.node_limit,
        seeds=args.seeds,
        time_limit_s=args.time_limit,
    )
    report = to_markdown(benchmark)
    print()
    print(report)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(report)
    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(benchmark, handle, indent=2)
    return benchmark


if __name__ == "__main__":
    main()
