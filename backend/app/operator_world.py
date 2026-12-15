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

from protocol.packet import ROVER_STATES, TEL_PACKET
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

from .replay import ReplayRecorder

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

ROVER_HOLDING = "HOLDING"
ROVER_FAULT = "FAULT"
ROVER_ESTOP = "E_STOP_LATCHED"

SAFETY_NOMINAL = "NOMINAL"
SAFETY_HOLD = "HOLDING"
SAFETY_FAULT = "FAULT"
SAFETY_ESTOP = "E_STOP_LATCHED"

PAUSED_STATES = (ROVER_HOLDING, ROVER_FAULT, ROVER_ESTOP)

TICKS_PER_STEP = 5  # 500 ms of planned time per dashboard step

# Map protocol telemetry states to the dashboard display states.
LIVE_STATE = {
    "UNARMED": "UNARMED",
    "IDLE": "IDLE",
    "MOVING": "MOVING",
    "WATCHDOG": "WATCHDOG",
    "OBSTACLE": "OBSTACLE",
    "STALL": "STALL",
    "ESTOP": ROVER_ESTOP,
}

LIVE_SAFETY = {
    "UNARMED": SAFETY_NOMINAL,
    "IDLE": SAFETY_NOMINAL,
    "MOVING": SAFETY_NOMINAL,
    "WATCHDOG": SAFETY_HOLD,
    "OBSTACLE": SAFETY_HOLD,
    "STALL": SAFETY_FAULT,
    ROVER_ESTOP: SAFETY_ESTOP,
}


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
        self.replay = ReplayRecorder()
        self._event_mark = 0
        self.live_feed = {
            "source": "SIMULATION",
            "enabled": False,
            "host": "",
            "port": 0,
            "packets": 0,
            "invalid_packets": 0,
            "last_packet_at": None,
            "last_packet_age_s": None,
            "pose_source": "SIMULATION",
            "error": "",
        }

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
            "safety_state": SAFETY_NOMINAL,
            "hold_reason": "",
            "task_id": "",
            "comm": "ONLINE",
            "source": "SIMULATION",
            "pose_source": "SIMULATION",
            "localization": POSE_VALID,
            "pose_age_s": 0.0,
            "last_telemetry_s": 0.0,
            "linear_m_s": 0.0,
            "angular_rad_s": 0.0,
            "battery_mv": None,
            "session_id": None,
            "sequence": None,
            "live_packets": 0,
            "_live": False,
            "_pose_seen_at": time.time(),
            "_telemetry_at": time.time(),
            "_hold_tick": None,
            "_estop_tick": None,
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

    # -- live UDP feed ----------------------------------------------------

    def set_live_feed_status(self, enabled, host="", port=0, error=""):
        """Record whether the dashboard UDP receiver is running."""

        with self.lock:
            self.live_feed["enabled"] = bool(enabled)
            if host:
                self.live_feed["host"] = host
            if port:
                self.live_feed["port"] = int(port)
            self.live_feed["error"] = str(error or "")

    def note_invalid_live_packet(self):
        with self.lock:
            self.live_feed["invalid_packets"] += 1

    def _live_rover(self, robot_id):
        key = f"r{int(robot_id)}"
        rover = self.rovers.get(key)
        if rover is None:
            self._add_rover(key, "N-1-0", battery=0.0)
            rover = self.rovers[key]
            rover["comm"] = "ONLINE"
        return key, rover

    def apply_telemetry(self, packet, now=None):
        """Apply one decoded telemetry packet from the live UDP link."""

        if getattr(packet, "packet_type", None) != TEL_PACKET:
            raise ValueError("expected a telemetry packet")
        protocol_state = ROVER_STATES.get(packet.rover_state)
        if protocol_state is None:
            raise ValueError("invalid telemetry rover_state")
        now = time.time() if now is None else float(now)
        with self.lock:
            key, rover = self._live_rover(packet.robot_id)
            previous_state = rover.get("state")
            state = LIVE_STATE[protocol_state]
            rover["source"] = "LIVE_UDP"
            rover["_live"] = True
            rover["state"] = state
            rover["safety_state"] = LIVE_SAFETY[state]
            rover["fault_flags"] = int(packet.fault_flags)
            rover["linear_m_s"] = round(packet.velocity_mm_s / 1000.0, 3)
            rover["angular_rad_s"] = round(
                packet.angular_velocity_mrad_s / 1000.0, 3
            )
            rover["session_id"] = int(packet.session_id)
            rover["sequence"] = int(packet.sequence)
            rover["battery_mv"] = int(packet.battery_mv)
            if packet.battery_mv:
                rover["battery"] = round(
                    max(0.0, min(100.0, packet.battery_mv / 74.0)), 1
                )
            else:
                # UDP telemetry reported no battery reading; do not keep the
                # simulated percentage as if it came from the live rover.
                rover["battery"] = None
            rover["comm"] = "ONLINE"
            rover["_telemetry_at"] = now
            rover["last_telemetry_s"] = 0.0
            rover["live_packets"] = rover.get("live_packets", 0) + 1

            feed = self.live_feed
            if feed["source"] != "LIVE_UDP":
                self._event("LIVE_TELEMETRY", f"{key} UDP online")
            feed["source"] = "LIVE_UDP"
            feed["packets"] += 1
            feed["last_packet_at"] = now
            if previous_state != state and rover["live_packets"] > 1:
                self._event("ROVER_STATE", f"{key}: {previous_state} -> {state}")
        return rover

    def apply_live_pose(self, robot_id, x_m, y_m, theta_rad, now=None,
                        source="HIL_TRUTH"):
        """Apply a live pose update (HIL ground truth or an external pose)."""

        now = time.time() if now is None else float(now)
        values = (x_m, y_m, theta_rad, now)
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                   and math.isfinite(v) for v in values):
            raise ValueError("live pose values must be finite numbers")
        key = str(robot_id)
        if key.startswith("r") and key[1:].isdigit():
            key = f"r{int(key[1:])}"
        with self.lock:
            rover = self.rovers.get(key)
            if rover is None:
                self._add_rover(key, "N-1-0", battery=0.0)
                rover = self.rovers[key]
            rover["x_m"] = round(float(x_m), 3)
            rover["y_m"] = round(float(y_m), 3)
            rover["theta_rad"] = round(float(theta_rad), 3)
            rover["node_id"] = self._nearest_node_id(x_m, y_m)
            rover["_pose_seen_at"] = now
            rover["pose_age_s"] = 0.0
            rover["localization"] = POSE_VALID
            rover["pose_source"] = source
            rover["_live"] = True
            self.live_feed["pose_source"] = source
        return rover

    def _nearest_node_id(self, x_m, y_m):
        return min(
            self.arena.nodes.values(),
            key=lambda node: (node.x_m - x_m) ** 2 + (node.y_m - y_m) ** 2,
        ).node_id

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
            "cost_ticks": None,
            "created_tick": self.tick,
            "reason": "",
            "trigger": "",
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

            from planning.allocation import (
                REASON_COST,
                Task,
                recompute_on_completion,
            )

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
            )

            by_id = {t["task_id"]: t for t in unfinished}
            assignments = list(outcome.moves)
            for move in assignments:
                task = by_id[move.task_id]
                rover = self.rovers[move.to_robot]
                task["state"] = TASK_ASSIGNED
                task["robot_id"] = move.to_robot
                task["reason"] = REASON_COST
                task["trigger"] = move.reason
                task["cost_ticks"] = move.cost_ticks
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

    # -- operator actions -------------------------------------------------

    def hold(self, robot_id, reason="operator hold"):
        """Stop a rover at its present pose and hold its task."""

        with self.lock:
            rover = self._rover(robot_id)
            if rover["state"] == ROVER_ESTOP:
                raise ValueError(f"{robot_id} is in emergency stop")
            if rover["state"] == ROVER_HOLDING:
                return rover["state"]
            plan = self._active_plan(robot_id)
            if plan:
                plan["paused"] = True
            rover["state"] = ROVER_HOLDING
            rover["safety_state"] = SAFETY_HOLD
            rover["hold_reason"] = reason
            rover["_hold_tick"] = self.tick
            self._event("HOLD", f"{robot_id}: {reason}")
            self._capture()
            return rover["state"]

    def resume(self, robot_id):
        """Release a hold and move the plan forward by the held time."""

        with self.lock:
            rover = self._rover(robot_id)
            if rover["state"] != ROVER_HOLDING:
                raise ValueError(f"{robot_id} is not on hold")
            plan = self._active_plan(robot_id)
            if plan:
                held = self.tick - (rover["_hold_tick"] or self.tick)
                self._shift_plan(plan, held)
                plan["paused"] = False
            rover["_hold_tick"] = None
            rover["hold_reason"] = ""
            rover["safety_state"] = SAFETY_NOMINAL
            rover["state"] = (
                "MOVING" if plan else ("READY" if rover["task_id"] else "IDLE")
            )
            self._event("RESUME", robot_id)
            self._capture()
            return rover["state"]

    def clear_fault(self, robot_id):
        """Clear a latched fault after the cause is gone."""

        with self.lock:
            rover = self._rover(robot_id)
            if rover["state"] != ROVER_FAULT:
                raise ValueError(f"{robot_id} has no fault to clear")
            rover["fault_flags"] = 0
            rover["safety_state"] = SAFETY_NOMINAL
            rover["state"] = "READY" if rover["task_id"] else "IDLE"
            self._event("FAULT_CLEARED", robot_id)
            self._capture()
            return rover["state"]

    def estop(self, robot_id=None):
        """Latch the emergency stop for one rover or the whole fleet."""

        with self.lock:
            targets = [robot_id] if robot_id else sorted(self.rovers)
            for target in targets:
                rover = self._rover(target)
                plan = self._active_plan(target)
                if plan:
                    plan["paused"] = True
                rover["state"] = ROVER_ESTOP
                rover["safety_state"] = SAFETY_ESTOP
                rover["_estop_tick"] = self.tick
                self._event("ESTOP", target)
            self._capture()
            return targets

    def reset_estop(self, robot_id=None):
        """Reset a latched emergency stop. Motion does not restart by itself."""

        with self.lock:
            targets = [robot_id] if robot_id else sorted(self.rovers)
            cleared = []
            for target in targets:
                rover = self._rover(target)
                if rover["state"] != ROVER_ESTOP:
                    continue
                plan = self._active_plan(target)
                if plan:
                    stopped = self.tick - (rover["_estop_tick"] or self.tick)
                    self._shift_plan(plan, stopped)
                    plan["paused"] = False
                rover["_estop_tick"] = None
                rover["safety_state"] = SAFETY_NOMINAL
                rover["state"] = (
                    "MOVING" if plan else ("READY" if rover["task_id"] else "IDLE")
                )
                cleared.append(target)
                self._event("ESTOP_RESET", target)
            self._capture()
            return cleared

    def _rover(self, robot_id):
        try:
            return self.rovers[robot_id]
        except KeyError:
            raise KeyError(f"unknown rover {robot_id}")

    @staticmethod
    def _shift_plan(plan, ticks):
        if not ticks:
            return
        for waypoint in plan["waypoints"]:
            waypoint["planned_tick"] += ticks
        plan["start_tick"] = plan.get("start_tick", 0) + ticks

    # -- simulation -------------------------------------------------------

    def step(self, ticks=TICKS_PER_STEP):
        with self.lock:
            self.tick += ticks
            now = time.time()
            self.last_telemetry = now

            for robot_id, rover in self.rovers.items():
                if rover.get("_live"):
                    telemetry_age = max(0.0, now - rover["_telemetry_at"])
                    pose_age = max(0.0, now - rover["_pose_seen_at"])
                    rover["last_telemetry_s"] = round(telemetry_age, 3)
                    rover["comm"] = (
                        "ONLINE" if telemetry_age < 1.0 else "LOST"
                    )
                    rover["pose_age_s"] = round(pose_age, 3)
                    if rover.get("pose_source") in (None, "SIMULATION"):
                        # UDP telemetry carries no pose. Keep the last pose
                        # visible, but never present it as a current position.
                        rover["localization"] = POSE_STALE
                    else:
                        rover["localization"] = self._validity(pose_age)
                    continue

                plan = self._active_plan(robot_id)
                # Pose age is measured against the last accepted observation,
                # so a stopped feed shows STALE instead of a current position.
                rover["pose_age_s"] = round(
                    max(0.0, now - rover["_pose_seen_at"]), 3
                )
                rover["localization"] = self._validity(rover["pose_age_s"])
                rover["_pose_seen_at"] = now
                rover["last_telemetry_s"] = round(
                    max(0.0, now - rover["_telemetry_at"]), 3
                )
                rover["_telemetry_at"] = now

                # A hold, a fault or a latched E-stop stops motion.
                if rover["state"] in PAUSED_STATES:
                    continue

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
            # Live telemetry is authoritative; never overwrite it with a plan.
            if self.live_feed["source"] != "LIVE_UDP" and any(
                task["state"] == TASK_QUEUED for task in self.tasks
            ):
                self.replan()

            self._capture()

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

    def _capture(self):
        """Store one replay frame; events since the last frame go with it."""

        self.replay.record(
            tick=self.tick,
            clock_s=self.tick * TICK_MS / 1000.0,
            rovers=self.rovers,
            tasks=self.tasks,
            events=self.events[self._event_mark:],
            reservations=self.reservations(),
        )
        self._event_mark = len(self.events)

    def snapshot(self):
        with self.lock:
            plans = {}
            for robot_id, history in self.plans.items():
                plans[robot_id] = history[-4:]
            live_feed = dict(self.live_feed)
            last_packet = live_feed.get("last_packet_at")
            if last_packet is None:
                live_feed["last_packet_age_s"] = None
            else:
                live_feed["last_packet_age_s"] = round(
                    max(0.0, time.time() - last_packet), 3
                )
            live_feed.pop("last_packet_at", None)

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
                "live_feed": live_feed,
            }

    def map_snapshot(self):
        with self.lock:
            return self.arena.as_dict()
