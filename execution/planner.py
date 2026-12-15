"""Run the Team B planner for one task and return an execution plan (4.4).

This is the join between planning and execution: one space-time A* route on the
agreed map version becomes a plan dict that the execution manager validates and
runs. The waypoints carry world coordinates and the planned tick, so the
supervisor follows the same route the planner reported.
"""

from planning.maps import build_topometric_map
from planning.plans import Plan, empty_plan
from planning.st_a_star import path_to_waypoints, space_time_a_star

__all__ = ["route_plan", "ArenaNotFound"]


class ArenaNotFound(LookupError):
    """Raised when the map version has no builder."""


def arena_for(map_version="ants-arena-v1"):
    if map_version != "ants-arena-v1":
        raise ArenaNotFound(f"no map builder for {map_version}")
    return build_topometric_map()


def route_plan(arena, robot_id, task_id, start_node, goal_node,
               start_tick=0, horizon=None, metadata=None):
    """Plan one route and return a plan dict, SUCCESS or a failed attempt."""

    map_version = arena.map_version
    result = space_time_a_star(
        arena, start_node, goal_node, start_tick=start_tick, horizon=horizon,
    )
    if result.status != "SUCCESS":
        return empty_plan(
            robot_id, task_id, map_version, result.status,
            result.reason or "planner found no route",
            start_node=start_node, goal_node=goal_node,
        ).as_dict()
    notes = dict(metadata or {})
    notes.update({"start_node": start_node, "goal_node": goal_node,
                  "arrival_tick": result.path[-1][1],
                  "planner": "space-time-a-star"})
    plan = Plan(
        robot_id=robot_id,
        task_id=task_id,
        status="SUCCESS",
        map_version=map_version,
        waypoints=path_to_waypoints(arena, result.path),
        metadata=notes,
    )
    return plan.as_dict()


def plan_for_task(robot_id, task_id, start_node, goal_node, map_version="ants-arena-v1",
                  start_tick=0, horizon=None):
    """Convenience wrapper that builds the arena first."""

    return route_plan(arena_for(map_version), robot_id, task_id, start_node,
                      goal_node, start_tick=start_tick, horizon=horizon)
