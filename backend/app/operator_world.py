"""
Operator world model for the Digital Twin.

This is a read-mostly simulation of what the dashboard must show: rover poses,
localization validity, task lifecycle, active and superseded plans, zone
reservations and planner status. It is a viewer model, not a control loop.

Rules from the project plan that this module follows:

- The dashboard never sends wheel-level commands.
- A stale or invalid pose is shown as stale, never as a current position.
- Every plan keeps plan_id and map_version; superseded plans stay visible.
- Reservations expose requested/granted/occupied/releasing/blocked states and
  the rover that owns the zone.
"""

import math
import threading
import time

from planning.cbs import plan_multi_robot
from planning.maps import (
    CELL_PITCH_M,
    GRID_COLS,
    GRID_ROWS,
    TICK_MS,
    build_grid_map,
    build_topometric_map,
)
from planning.scenarios import s1_corridor_swap_with_bay, s6_parked_obstruction

POSE_VALID = "VALID"
POSE_DEGRADED = "DEGRADED"
POSE_STALE = "STALE"
POSE_INVALID = "INVALID"

TASK_QUEUED = "QUEUED"
TASK_ASSIGNED = "ASSIGNED"
TASK_IN_PROGRESS = "IN_PROGRESS"
TASK_COMPLETED = "COMPLETED"
TASK_FAILED = "FAILED"

RES_REQUESTED = "REQUESTED"
RES_GRANTED = "GRANTED"
RES_OCCUPIED = "OCCUPIED"
RES_RELEASING = "RELEASING"
RES_BLOCKED = "BLOCKED"

TICKS_PER_STEP = 5  # 500 ms of planned time per dashboard step


class OperatorWorld:
    """Simulated fleet state shared by the REST and WebSocket endpoints."""

    def __init__(self, seed_scenario="S1"):
        self.lock = threading.RLock()
        self.arena = build_topometric_map()
        self.grid = build_grid_map()
        self.tick = 0
        self.started_at = time.time()
        self.last_telemetry = time.time()
        self.rovers = {}
        self.tasks = []
        self.plans = {}  # robot_id -> list of plan dicts, newest last
        self.planner_status = {"status": "IDLE", "reason": "", "at_tick": 0}
        self.events = []
        self._task_counter = 0

        self._add_rover("r1", "N-1-0", battery=92.0)
        self._add_rover("r2", "N-9-16", battery=78.0)
        self._add_rover("r3", "N-5-3", battery=64.0)

        self._seed(seed_scenario)

    # -- setup ------------------------------------------------------------

    def _add_rover(self, robot_id, node_id, battery):
        node = self.arena.node(node_id)
        self.rovers[robot_id] = {
            "robot_id": robot_id,
            "node_id": node_id,
            "x_m": node.x_m,
            "y_m": node.y_m,
            "theta_rad": 0.0,
            "state": "IDLE",
            "battery": battery,
            "fault_flags": 0,
            "task_id": "",
            "comm": "ONLINE",
            "localization": POSE_VALID,
            "pose_age_s": 0.0,
            "last_telemetry_s": 0.0,
            "_pose_seen_at": time.time(),
        }

    def _seed(self, seed_scenario):
        """Start with two queued tasks so the first screen shows real data."""

        if seed_scenario == "S6":
            scenario = s6_parked_obstruction()
        else:
            scenario = s1_corridor_swap_with_bay()

        for task in scenario.tasks:
            self.submit_task(task.pickup_node, task.dropoff_node)
        self.replan()

    # -- operator actions -------------------------------------------------

    def submit_task(self, pickup_node, dropoff_node, priority=0):
        for node_id in (pickup_node, dropoff_node):
            self.arena.node(node_id)  # raises MapError for an unknown node
        if pickup_node == dropoff_node:
            raise ValueError("pickup and drop-off must be different nodes")

        self._task_counter += 1
        task = {
            "task_id": f"T{self._task_counter:03d}",
            "pickup_node": pickup_node,
            "dropoff_node": dropoff_node,
            "priority": int(priority),
            "state": TASK_QUEUED,
            "robot_id": "",
            "plan_id": "",
            "created_tick": self.tick,
            "reason": "",
        }
        self.tasks.append(task)
        self._event("TASK_QUEUED", f"{task['task_id']} {pickup_node} -> {dropoff_node}")
        return task

    def replan(self):
        """Allocate queued tasks, then plan every assigned rover."""

        with self.lock:
            queued = [t for t in self.tasks if t["state"] == TASK_QUEUED]
            if not queued:
                return self.planner_status

            from planning.allocation import Task, recompute_on_completion

            # Every unfinished task is offered, not only the queued ones, so
            # the no-churn rule runs on every replan. That rule keeps a task
            # with its present owner and gives new work only to a free rover,
            # such as a rover that just completed a task.
            unfinished = [
                t
                for t in self.tasks
                if t["state"] in (TASK_QUEUED, TASK_ASSIGNED, TASK_IN_PROGRESS)
            ]
            free_rovers = {
                robot_id: rover["node_id"]
                for robot_id, rover in sorted(self.rovers.items())
                if rover["state"] != "MOVING" and not rover["task_id"]
            }
            if not free_rovers:
                self.planner_status = {
                    "status": "NO_FREE_ROVER",
                    "reason": "every rover is already assigned",
                    "at_tick": self.tick,
                }
                return self.planner_status

            batteries = {
                robot_id: rover["battery"]
                for robot_id, rover in self.rovers.items()
            }
            owners = {
                task["task_id"]: task["robot_id"]
                for task in unfinished
                if task["robot_id"] in self.rovers
                and self.rovers[task["robot_id"]]["task_id"] == task["task_id"]
            }
            outcome = recompute_on_completion(
                self.arena,
                task_owners=owners,
                rover_start_nodes={
                    robot_id: rover["node_id"]
                    for robot_id, rover in self.rovers.items()
                },
                remaining_tasks=[
                    Task(
                        task_id=t["task_id"],
                        pickup_node=t["pickup_node"],
                        dropoff_node=t["dropoff_node"],
                        priority=t["priority"],
                    )
                    for t in unfinished
                ],
                battery_percent=batteries,
            )

            by_id = {t["task_id"]: t for t in unfinished}
            assignments = list(outcome.moves)
            for move in assignments:
                task = by_id[move.task_id]
                rover = self.rovers[move.to_robot]
                task["state"] = TASK_ASSIGNED
                task["robot_id"] = move.to_robot
                task["reason"] = move.reason
                rover["task_id"] = task["task_id"]
                rover["state"] = "IDLE"
                self._event(
                    "TASK_ASSIGNED",
                    f"{task['task_id']} -> {move.to_robot} ({move.cost_ticks} ticks)",
                )

            for task_id in outcome.unassigned_tasks:
                task = by_id[task_id]
                task["state"] = TASK_FAILED
                task["reason"] = outcome.reason or "no free rover"
                self._event("TASK_FAILED", f"{task_id}: {task['reason']}")

            if not assignments:
                self.planner_status = {
                    "status": "SUCCESS" if outcome.complete else "NO_ROUTE",
                    "reason": outcome.reason,
                    "at_tick": self.tick,
                }
                return self.planner_status

            # The displayed route runs to the drop-off node so the task has one
            # visible end point. Pickup dwell and the two-leg split belong to
            # the execution manager, not to this viewer model.
            agents = {}
            for move in assignments:
                task = by_id[move.task_id]
                agents[move.to_robot] = {
                    "start": self.rovers[move.to_robot]["node_id"],
                    "goal": task["dropoff_node"],
                    "task_id": task["task_id"],
                }

            result = plan_multi_robot(self.arena, agents)

            self.planner_status = {
                "status": result.status,
                "reason": result.reason,
                "at_tick": self.tick,
                "planner": "cbs" if result.plans and not result.fallback_used else "prioritised_fallback",
                "expansions": result.expansions,
            }

            for robot_id, plan in result.plans.items():
                if robot_id not in self.rovers:
                    continue
                if not plan.executable:
                    self.rovers[robot_id]["task_id"] = ""
                    continue
                payload = plan.as_dict()
                payload["start_tick"] = self.tick
                payload["created_tick"] = self.tick
                payload["active"] = True
                history = self.plans.setdefault(robot_id, [])
                for old in history:
                    old["active"] = False
                history.append(payload)
                task = self._task(payload["task_id"])
                if task:
                    task["plan_id"] = payload["plan_id"]
                self.rovers[robot_id]["state"] = "MOVING"
                self._event(
                    "PLAN_ACTIVE",
                    f"{payload['plan_id']} for {robot_id} ({payload['task_id']})",
                )

            if result.status != "SUCCESS":
                for move in assignments:
                    task = by_id[move.task_id]
                    task["state"] = TASK_FAILED
                    task["reason"] = result.reason or "planning failed"
                    self.rovers[move.to_robot]["task_id"] = ""

            return self.planner_status

    # -- simulation -------------------------------------------------------

    def step(self, ticks=TICKS_PER_STEP):
        with self.lock:
            self.tick += ticks
            self.last_telemetry = time.time()

            for robot_id, rover in self.rovers.items():
                plan = self._active_plan(robot_id)
                # Pose age is measured against the last accepted observation,
                # so a stopped feed shows STALE instead of a current position.
                rover["pose_age_s"] = round(
                    max(0.0, time.time() - rover["_pose_seen_at"]), 3
                )
                rover["localization"] = self._validity(rover["pose_age_s"])
                rover["_pose_seen_at"] = time.time()
                rover["last_telemetry_s"] = 0.0

                if not plan:
                    rover["state"] = "IDLE" if not rover["task_id"] else "READY"
                    continue

                node_id, fraction = self._pose_on_plan(plan, self.tick)
                current = self.arena.node(node_id)
                rover["node_id"] = node_id
                rover["x_m"] = current.x_m
                rover["y_m"] = current.y_m
                if fraction is not None:
                    other = self.arena.node(fraction[0])
                    rover["x_m"] = current.x_m + (other.x_m - current.x_m) * fraction[1]
                    rover["y_m"] = current.y_m + (other.y_m - current.y_m) * fraction[1]
                    rover["theta_rad"] = math.atan2(
                        other.y_m - current.y_m, other.x_m - current.x_m
                    )
                else:
                    rover["theta_rad"] = self._neighbour_heading(node_id)

                rover["battery"] = max(0.0, round(rover["battery"] - 0.002 * ticks, 3))

                task = self._task(rover["task_id"])
                if task and task["state"] == TASK_ASSIGNED:
                    task["state"] = TASK_IN_PROGRESS

                last_tick = plan["waypoints"][-1]["planned_tick"]
                if self.tick >= last_tick:
                    self._finish_plan(robot_id, plan)

            # A completion frees a rover. Recompute at once if work is waiting,
            # so the completed task's rover can take the next task.
            if any(task["state"] == TASK_QUEUED for task in self.tasks):
                self.replan()

    def _finish_plan(self, robot_id, plan):
        rover = self.rovers[robot_id]
        rover["node_id"] = plan["waypoints"][-1]["node_id"]
        rover["x_m"] = plan["waypoints"][-1]["x_m"]
        rover["y_m"] = plan["waypoints"][-1]["y_m"]
        rover["state"] = "IDLE"
        rover["task_id"] = ""
        plan["active"] = False
        plan["completed"] = True

        task = self._task(plan["task_id"])
        if task:
            task["state"] = TASK_COMPLETED
            task["plan_id"] = plan["plan_id"]
            self._event("TASK_COMPLETED", f"{task['task_id']} by {robot_id}")

    def _pose_on_plan(self, plan, tick):
        waypoints = plan["waypoints"]
        previous = waypoints[0]
        for waypoint in waypoints:
            if waypoint["planned_tick"] <= tick:
                previous = waypoint
                continue
            span = waypoint["planned_tick"] - previous["planned_tick"]
            fraction = 0.0 if span <= 0 else (tick - previous["planned_tick"]) / span
            return previous["node_id"], (waypoint["node_id"], fraction)
        return waypoints[-1]["node_id"], None

    def _neighbour_heading(self, node_id):
        neighbours = self.arena.neighbours(node_id)
        if not neighbours:
            return 0.0
        other = self.arena.node(neighbours[0][0])
        node = self.arena.node(node_id)
        return math.atan2(other.y_m - node.y_m, other.x_m - node.x_m)

    @staticmethod
    def _validity(age_s):
        if age_s < 0.7:
            return POSE_VALID
        if age_s < 1.5:
            return POSE_DEGRADED
        return POSE_STALE

    # -- reservations -----------------------------------------------------

    def reservations(self):
        """Derive zone reservations from active plans.

        A zone is claimed over the tick interval it is traversed. When two
        active plans claim the same zone at overlapping ticks, the later
        claimant is BLOCKED and names the rover it waits for.
        """

        claims = []
        for robot_id, history in self.plans.items():
            plan = self._active_plan(robot_id)
            if not plan:
                continue
            for zone_id, start, end in self._plan_zones(plan):
                claims.append((zone_id, robot_id, start, end))

        claims.sort(key=lambda claim: (claim[2], claim[1]))
        out = []
        for zone_id, robot_id, start, end in claims:
            blocker = None
            for other_zone, other_robot, other_start, other_end in claims:
                if other_zone != zone_id or other_robot == robot_id:
                    continue
                if other_start <= end and start <= other_end:
                    if (other_start, other_robot) < (start, robot_id):
                        blocker = other_robot
                        break

            if blocker:
                state = RES_BLOCKED
            elif self.tick < start:
                state = RES_REQUESTED
            elif self.tick < end:
                state = RES_OCCUPIED if self.tick > start else RES_GRANTED
            else:
                state = RES_RELEASING

            # Drop claims that were released a while ago so the map stays clear.
            if state == RES_RELEASING and self.tick > end + 40:
                continue

            out.append(
                {
                    "zone_id": zone_id,
                    "robot_id": robot_id,
                    "state": state,
                    "start_tick": start,
                    "end_tick": end,
                    "blocked_by": blocker or "",
                }
            )
        return out

    def _plan_zones(self, plan):
        zones = []
        waypoints = plan["waypoints"]
        for start, end in zip(waypoints, waypoints[1:]):
            if start["node_id"] == end["node_id"]:
                continue
            zone = self.arena.zone_of(start["node_id"], end["node_id"])
            zones.append((zone, start["planned_tick"], end["planned_tick"]))
        return zones

    # -- snapshots --------------------------------------------------------

    def _active_plan(self, robot_id):
        for plan in reversed(self.plans.get(robot_id, [])):
            if plan.get("active"):
                return plan
        return None

    def _task(self, task_id):
        for task in self.tasks:
            if task["task_id"] == task_id:
                return task
        return None

    def _event(self, kind, detail):
        self.events.append({"tick": self.tick, "kind": kind, "detail": detail})
        del self.events[:-200]

    def snapshot(self):
        with self.lock:
            plans = {}
            for robot_id, history in self.plans.items():
                plans[robot_id] = history[-4:]

            return {
                "map_version": self.arena.map_version,
                "tick": self.tick,
                "tick_ms": TICK_MS,
                "clock_s": round(self.tick * TICK_MS / 1000.0, 2),
                "keeper": {
                    "pose_validity_rules": {
                        "VALID": "< 0.7 s pose age",
                        "DEGRADED": "< 1.5 s pose age",
                        "STALE": ">= 1.5 s pose age",
                    }
                },
                "arena": {
                    "rows": GRID_ROWS,
                    "cols": GRID_COLS,
                    "cell_pitch_m": CELL_PITCH_M,
                    "nodes": [n.as_dict() for n in self.arena.nodes.values()],
                    "edges": [e.as_dict() for e in self.arena.edges],
                    "zones": sorted({e.zone_id for e in self.arena.edges}),
                },
                "rovers": list(self.rovers.values()),
                "tasks": self.tasks,
                "plans": plans,
                "reservations": self.reservations(),
                "planner": self.planner_status,
                "events": self.events[-30:],
            }

    def map_snapshot(self):
        with self.lock:
            return self.arena.as_dict()
