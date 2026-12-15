"""
Multi-rover planning: CBS with a prioritised fallback.

Rules taken from the project plan:

- CBS branches on the first detected vertex or edge conflict, adds the
  corresponding constraints for both rovers and replans only the affected
  rovers.
- A CBS timeout or node-limit hit must lead to a validated prioritised plan or
  to a safe hold. It must never produce a partial path that is marked SUCCESS.
- Every replan creates a new plan_id.
- Plan statuses are SUCCESS, NO_PATH, TIMEOUT and INVALID_INPUT.
"""

from dataclasses import dataclass, field
import time

from .conflicts import (
    CBS_CONFLICT_KINDS,
    detect_conflicts,
    first_cbs_conflict,
)
from .plans import (
    INVALID_INPUT,
    NO_PATH,
    SUCCESS,
    TIMEOUT,
    Plan,
    empty_plan,
)
from .st_a_star import (
    HORIZON_SLACK_TICKS,
    MIN_HORIZON_TICKS,
    path_edge_constraints,
    space_time_a_star,
)

CBS_NODE_LIMIT = 3000
OFFLINE_TIME_LIMIT_S = 60.0
# The plan reports a 200-tick A* horizon. One 0.15 m cell costs 6 ticks at
# 0.25 m/s, so 200 ticks covers about 5 m (the arena is 2.55 m long), but a
# crowded route can wait longer. The planner therefore uses a length-aware
# horizon: 3 x the free-space route plus 200 ticks, with 200 ticks as the
# minimum. This deviation is recorded in docs/TEAM_B_VERIFICATION.md.
REPORTED_A_STAR_HORIZON_TICKS = 200
A_STAR_HORIZON_TICKS = None
DWELL_TICKS = 1
# A crowded instance can force a long wait, so a fallback agent that finds no
# route is retried with extra horizon before the whole batch is called
# infeasible. S8 with 8 rovers failed on this, not on the map.
FALLBACK_HORIZON_STEPS = (0, 200, 600, 1400)
FALLBACK_ORDERINGS = ("longest_first", "shortest_first")
FALLBACK_REPAIR_ROUNDS = 6


@dataclass
class CBSResult:
    status: str
    plans: dict = field(default_factory=dict)
    reason: str = ""
    expansions: int = 0
    generated_nodes: int = 0
    conflicts: list = field(default_factory=list)
    fallback_used: bool = False
    elapsed_s: float = 0.0

    @property
    def executable(self):
        return self.status == SUCCESS and all(p.executable for p in self.plans.values())


def _agent_starts(agents):
    """Normalise agents into {robot: (start_node, goal_node, task_id)}."""

    if not isinstance(agents, dict) or not agents:
        return None, "agents must be a non-empty mapping"

    normalised = {}
    for robot_id, spec in agents.items():
        if isinstance(spec, dict):
            start = spec.get("start")
            goal = spec.get("goal")
            task_id = spec.get("task_id", "")
        else:
            try:
                start, goal, *rest = spec
            except (TypeError, ValueError):
                return None, f"agent {robot_id} needs (start, goal)"
            task_id = rest[0] if rest else ""
        if not start or not goal:
            return None, f"agent {robot_id} needs a start and a goal"
        normalised[robot_id] = (start, goal, task_id)
    return normalised, ""


def _constraints_for(constraints, robot_id):
    return constraints.get(robot_id, (frozenset(), frozenset()))


def _plans_from_paths(arena, normalised, paths, planner, extra_metadata=None):
    plans = {}
    for robot_id, path in paths.items():
        _start, goal, task_id = normalised[robot_id]
        metadata = {
            "planner": planner,
            "start_node": path[0][0],
            "goal_node": goal,
            "cost_ticks": path[-1][1] - path[0][1],
        }
        metadata.update(extra_metadata or {})
        plans[robot_id] = Plan(
            robot_id=robot_id,
            task_id=task_id,
            status=SUCCESS,
            map_version=arena.map_version,
            waypoints=[],  # filled below to keep the import local
            metadata=metadata,
        )
    return plans


def _waypoints(arena, path):
    from .st_a_star import path_to_waypoints

    return path_to_waypoints(arena, path)


def plan_multi_robot(
    arena,
    agents,
    node_limit=CBS_NODE_LIMIT,
    time_limit_s=OFFLINE_TIME_LIMIT_S,
    horizon=A_STAR_HORIZON_TICKS,
    parked=None,
):
    """Plan all rovers with CBS, then fall back to prioritised planning."""

    normalised, error = _agent_starts(agents)
    if normalised is None:
        return CBSResult(INVALID_INPUT, reason=error)
    if arena is None:
        return CBSResult(INVALID_INPUT, reason="missing map")

    for robot_id, (start, goal, _task) in normalised.items():
        try:
            arena.node(start)
            arena.node(goal)
        except Exception as exc:  # MapError
            return CBSResult(INVALID_INPUT, reason=f"{robot_id}: {exc}")

    started = time.perf_counter()
    result = _cbs(normalised, arena, node_limit, time_limit_s, horizon, parked or {})
    result.elapsed_s = time.perf_counter() - started
    return result


def _cbs(normalised, arena, node_limit, time_limit_s, horizon, parked):
    deadline = time.perf_counter() + time_limit_s

    root_paths = {}
    root_expansions = 0
    for robot_id, (start, goal, _task) in sorted(normalised.items()):
        search = space_time_a_star(
            arena,
            start,
            goal,
            horizon=horizon,
            static_blocked=set(parked.values()),
        )
        if search.status != SUCCESS:
            return CBSResult(
                NO_PATH if search.status == NO_PATH else search.status,
                reason=f"{robot_id}: {search.reason or 'no independent route'}",
                expansions=root_expansions,
            )
        root_paths[robot_id] = search.path
        root_expansions += search.expansions

    # Immediate conflict-free root: no branching needed.
    if not [c for c in detect_conflicts(arena, root_paths, parked) if c.kind in CBS_CONFLICT_KINDS]:
        plans = _make_plans(arena, normalised, root_paths, "cbs")
        return CBSResult(SUCCESS, plans, expansions=root_expansions, generated_nodes=1)

    def cost_of(paths):
        return sum(path[-1][1] for path in paths.values())

    open_list = [
        (
            cost_of(root_paths),
            0,
            {robot: (frozenset(), frozenset()) for robot in normalised},
            root_paths,
        )
    ]
    counter = 1
    expansions = root_expansions
    generated = 1
    best_seen = 0

    while open_list:
        if time.perf_counter() > deadline:
            return _fallback(arena, normalised, horizon, parked, "cbs time limit reached", expansions, generated)
        if generated >= node_limit:
            return _fallback(arena, normalised, horizon, parked, "cbs node limit reached", expansions, generated)

        _cost, _order, constraints, paths = open_list.pop(0)
        open_list_conflicts = detect_conflicts(arena, paths, parked)
        conflict = first_cbs_conflict(open_list_conflicts)

        if conflict is None:
            plans = _make_plans(arena, normalised, paths, "cbs")
            return CBSResult(
                SUCCESS,
                plans,
                expansions=expansions,
                generated_nodes=generated,
                conflicts=open_list_conflicts,
            )

        best_seen = max(best_seen, generated)
        for robot_id in conflict.robots:
            vertex, edges = _constraints_for(constraints, robot_id)
            vertex = set(vertex)
            edges = set(edges)

            if conflict.kind == "VERTEX":
                vertex.add((conflict.node_ids[0], conflict.tick))
            elif conflict.segments:
                # Block the whole traversal interval in both directions; an
                # exact-tick block cannot stop a weighted edge that is already
                # occupied when a later rover enters it.
                own_segment = None
                for index, robot in enumerate(conflict.robots):
                    if robot == robot_id:
                        own_segment = conflict.segments[index]
                if own_segment is not None:
                    a, b, start, end = own_segment
                    edges.add((a, b, start, end))
                    edges.add((b, a, start, end))

            child_constraints = dict(constraints)
            child_constraints[robot_id] = (frozenset(vertex), frozenset(edges))

            start, goal, _task = normalised[robot_id]
            search = space_time_a_star(
                arena,
                start,
                goal,
                horizon=horizon,
                vertex_constraints=vertex,
                edge_constraints=edges,
                static_blocked=set(parked.values()),
            )
            expansions += search.expansions
            if search.status != SUCCESS:
                continue

            child_paths = dict(paths)
            child_paths[robot_id] = search.path
            open_list.append((cost_of(child_paths), counter, child_constraints, child_paths))
            counter += 1
            generated += 1

        open_list.sort(key=lambda item: (item[0], item[1]))

    return _fallback(arena, normalised, horizon, parked, "cbs exhausted all branches", expansions, generated)


def independent_planning(arena, agents, horizon=A_STAR_HORIZON_TICKS, parked=None):
    """Plan every rover on its own, with no conflict avoidance.

    This is the comparison baseline for section 5.4, not an executable
    planner. A ``SUCCESS`` result here only means that every rover found a
    route; the routes can still cross another rover. The caller must check
    the reported conflicts before it treats the result as a safe plan.
    """

    normalised, error = _agent_starts(agents)
    if normalised is None:
        return CBSResult(INVALID_INPUT, reason=error)
    if arena is None:
        return CBSResult(INVALID_INPUT, reason="missing map")

    parked = parked or {}
    paths = {}
    expansions = 0
    for robot_id, (start, goal, _task) in sorted(normalised.items()):
        try:
            arena.node(start)
            arena.node(goal)
        except Exception as exc:  # MapError
            return CBSResult(INVALID_INPUT, reason=f"{robot_id}: {exc}")
        search = space_time_a_star(
            arena,
            start,
            goal,
            horizon=horizon,
            static_blocked=set(parked.values()),
        )
        expansions += search.expansions
        if search.status != SUCCESS:
            return CBSResult(
                NO_PATH if search.status == NO_PATH else search.status,
                reason=f"{robot_id}: {search.reason or 'no independent route'}",
                expansions=expansions,
            )
        paths[robot_id] = search.path

    conflicts = detect_conflicts(arena, paths, parked)
    return CBSResult(
        SUCCESS,
        _make_plans(arena, normalised, paths, "independent_a_star"),
        expansions=expansions,
        conflicts=conflicts,
    )


def _make_plans(arena, normalised, paths, planner, fallback=False):
    plans = {}
    for robot_id, path in paths.items():
        _start, goal, task_id = normalised[robot_id]
        plans[robot_id] = Plan(
            robot_id=robot_id,
            task_id=task_id,
            status=SUCCESS,
            map_version=arena.map_version,
            waypoints=_waypoints(arena, path),
            metadata={
                "planner": planner,
                "start_node": path[0][0],
                "goal_node": goal,
                "cost_ticks": path[-1][1] - path[0][1],
            },
        )
    return plans


@dataclass
class _GreedyAttempt:
    status: str
    paths: dict = field(default_factory=dict)
    reason: str = ""


def _base_horizon(horizon, probe):
    """Explicit horizon, or the same length-aware rule as the A* search."""

    if horizon is not None:
        return int(horizon)
    return max(MIN_HORIZON_TICKS, probe.cost * 3 + HORIZON_SLACK_TICKS)


def _plan_in_order(arena, normalised, order, horizon, probes, parked):
    """Plan one order. A blocked agent gets extra horizon before giving up."""

    paths = {}
    vertex_constraints = set()
    edge_constraints = set()

    for robot_id in order:
        start, goal, _task = normalised[robot_id]
        base = _base_horizon(horizon, probes[robot_id])
        search = None
        for extra in FALLBACK_HORIZON_STEPS:
            search = space_time_a_star(
                arena,
                start,
                goal,
                horizon=base + extra,
                vertex_constraints=vertex_constraints,
                edge_constraints=edge_constraints,
                static_blocked=set(parked.values()),
            )
            if search.status == SUCCESS:
                break
        if search is None or search.status != SUCCESS:
            reason = search.reason if search else "no search result"
            return _GreedyAttempt(
                NO_PATH,
                reason=f"{robot_id}: prioritised fallback found no safe route ({reason})",
            )
        paths[robot_id] = search.path
        for node_id, tick in search.path:
            vertex_constraints.add((node_id, tick))
        for constraint in path_edge_constraints(search.path):
            edge_constraints.add(constraint)

    return _GreedyAttempt(SUCCESS, paths)


def prioritised_planning(arena, agents, horizon=A_STAR_HORIZON_TICKS, parked=None, dwell=DWELL_TICKS):
    """Bounded-time fallback: plan rovers in a priority order, then validate.

    Order: longest own shortest route first, then shortest first.

    Within one order a blocked agent is retried with extra horizon. If it is
    still blocked, it is promoted to the front of the order and the batch is
    planned again, up to ``FALLBACK_REPAIR_ROUNDS`` times. Promotion matters
    when a rover's only exit is used at the same tick by an earlier rover: no
    amount of waiting helps, but swapping the order does (S8 with 8 and 10
    rovers failed on exactly this).

    A rover that still cannot be planned blocks the batch: the caller must
    then hold, not execute a partial plan.
    """

    normalised, error = _agent_starts(agents)
    if normalised is None:
        return CBSResult(INVALID_INPUT, reason=error)
    if arena is None:
        return CBSResult(INVALID_INPUT, reason="missing map")

    parked = parked or {}
    probes = {}
    for robot_id, (start, goal, _task) in sorted(normalised.items()):
        probe = space_time_a_star(
            arena, start, goal, horizon=horizon, static_blocked=set(parked.values())
        )
        if probe.status != SUCCESS:
            return CBSResult(NO_PATH, reason=f"{robot_id}: {probe.reason}", fallback_used=True)
        probes[robot_id] = probe

    order = sorted(probes, key=lambda rid: (-probes[rid].cost, rid))
    promoted = set()
    last_reason = ""
    last_conflicts = []

    for _round in range(FALLBACK_REPAIR_ROUNDS):
        attempt = _plan_in_order(arena, normalised, order, horizon, probes, parked)
        blocked = ""
        if attempt.status == SUCCESS:
            conflicts = detect_conflicts(arena, attempt.paths, parked)
            blocking_conflicts = [
                conflict for conflict in conflicts
                if conflict.kind in CBS_CONFLICT_KINDS
            ]
            if not blocking_conflicts:
                plans = _make_plans(
                    arena, normalised, attempt.paths, "prioritised_fallback"
                )
                return CBSResult(SUCCESS, plans, conflicts=conflicts, fallback_used=True)
            last_reason = "prioritised fallback produced a conflicting route"
            last_conflicts = conflicts
            blocked = blocking_conflicts[0].robot_a
        else:
            last_reason = attempt.reason
            blocked = attempt.reason.split(":", 1)[0].strip()

        # Promote the cause of the failure and plan the batch again.
        if blocked in order and blocked not in promoted:
            promoted.add(blocked)
            order = [blocked] + [rid for rid in order if rid != blocked]
            continue

        # Promotion cannot help. Try the shortest-first order once.
        shortest = sorted(probes, key=lambda rid: (probes[rid].cost, rid))
        if order != shortest:
            order = shortest
            promoted = set()
            continue
        break

    return CBSResult(
        NO_PATH,
        reason=last_reason or "prioritised fallback found no safe route",
        conflicts=last_conflicts,
        fallback_used=True,
    )


def _fallback(arena, normalised, horizon, parked, reason, expansions, generated):
    fallback = prioritised_planning(arena, normalised, horizon=horizon, parked=parked)
    if fallback.status == SUCCESS:
        fallback.reason = reason
        fallback.expansions = expansions
        fallback.generated_nodes = generated
        fallback.fallback_used = True
        return fallback

    return CBSResult(
        TIMEOUT,
        reason=f"{reason}; prioritised fallback failed: {fallback.reason}",
        expansions=expansions,
        generated_nodes=generated,
        conflicts=fallback.conflicts,
        fallback_used=True,
    )


def hold_plans(arena, normalised, reason):
    """Safe hold: one non-executable plan per rover."""

    plans = {}
    for robot_id, (_start, _goal, task_id) in normalised.items():
        plans[robot_id] = empty_plan(
            robot_id, task_id, arena.map_version, NO_PATH, reason
        )
    return plans
