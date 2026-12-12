"""Supervisory state machine for one rover (section 4.4).

It joins a versioned team-B plan with a timestamped team-A pose. It never
executes a plan that is not SUCCESS and never sends a command from a stale or
invalid pose. States map to the ESP32 states, which own the wheel loop.
"""

import math

from perception.poses import INVALID, STALE
from planning.plans import SUCCESS

TICK_MS = 100

DISARMED = "DISARMED"
IDLE = "IDLE"
READY = "READY"
RUNNING = "RUNNING"
HOLDING = "HOLDING"
FAULT = "FAULT"
E_STOP_LATCHED = "E_STOP_LATCHED"

SUPERVISORY_STATES = (DISARMED, IDLE, READY, RUNNING, HOLDING, FAULT,
                      E_STOP_LATCHED)

ESP32_STATE = {
    DISARMED: "UNARMED",
    IDLE: "IDLE",
    READY: "IDLE",
    RUNNING: "MOVING",
    HOLDING: "IDLE",
    FAULT: "STALL",
    E_STOP_LATCHED: "ESTOP",
}

DEFAULT_MAX_SPEED_M_S = 0.25
DEFAULT_MAX_YAW_RAD_S = 1.2
DEFAULT_ARRIVE_M = 0.05
TURN_ALIGN_RAD = 0.15


class PlanRejected(ValueError):
    """Raised when a plan may not be executed."""


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) \
        and math.isfinite(value)


def validate_plan(raw, robot_id, map_version):
    """Check a plan dict from the planner before it can be executed."""

    if not isinstance(raw, dict):
        raise PlanRejected("plan must be a dict")
    for field in ("plan_id", "map_version", "robot_id", "task_id", "status"):
        if not isinstance(raw.get(field), str) or not raw.get(field):
            raise PlanRejected(f"plan {field} is missing")
    if raw["robot_id"] != robot_id:
        raise PlanRejected("plan belongs to another robot")
    if raw["map_version"] != map_version:
        raise PlanRejected(
            f"plan map_version {raw['map_version']} is not {map_version}"
        )
    if raw["status"] != SUCCESS:
        raise PlanRejected(f"plan status is {raw['status']}, not SUCCESS")
    waypoints = raw.get("waypoints")
    if not isinstance(waypoints, list) or not waypoints:
        raise PlanRejected("plan has no waypoints")

    previous_tick = None
    for waypoint in waypoints:
        if not isinstance(waypoint, dict):
            raise PlanRejected("waypoint must be a dict")
        if not all(_finite(waypoint.get(key)) for key in ("x_m", "y_m")):
            raise PlanRejected("waypoint position is not finite")
        if not isinstance(waypoint.get("node_id"), str) or not waypoint["node_id"]:
            raise PlanRejected("waypoint node_id is missing")
        tick = waypoint.get("planned_tick")
        if not isinstance(tick, int) or isinstance(tick, bool) or tick < 0:
            raise PlanRejected("waypoint planned_tick is not a tick")
        if previous_tick is not None and tick < previous_tick:
            raise PlanRejected("waypoint ticks are not ordered")
        previous_tick = tick
    return True


class Supervisor:
    """One rover: state, current plan, pose and the next safe command."""

    def __init__(self, robot_id, map_version="ants-arena-v1",
                 max_speed_m_s=DEFAULT_MAX_SPEED_M_S,
                 max_yaw_rad_s=DEFAULT_MAX_YAW_RAD_S,
                 arrive_m=DEFAULT_ARRIVE_M):
        self.robot_id = robot_id
        self.map_version = map_version
        self.max_speed_m_s = max_speed_m_s
        self.max_yaw_rad_s = max_yaw_rad_s
        self.arrive_m = arrive_m

        self.state = DISARMED
        self.session_id = 0
        self.plan = None
        self.pose = None
        self.reason = "waiting for a pose"
        self._waypoint = 0
        self._plan_start = None
        # A manual jog moves the rover without a plan, for the bench demo.
        self._manual = None

    # -- inputs -----------------------------------------------------------
    def update_pose(self, pose, now):
        self.pose = pose
        if pose.validity in (INVALID, STALE):
            if self.state == RUNNING:
                self.state = HOLDING
                self.reason = f"pose is {pose.validity}"
            return

    def adopt_session(self, session_id):
        """Record the first boot identity without resetting a fresh rover."""

        if self.session_id == 0:
            self.session_id = int(session_id)

    def new_session(self, session_id, now):
        """A new boot identity drops authority and any plan in progress."""

        if session_id == self.session_id:
            return
        self.session_id = session_id
        self.plan = None
        self._manual = None
        self._waypoint = 0
        self.state = DISARMED
        self.reason = "new boot identity; re-localise, re-arm and replan"

    def set_plan(self, raw, now):
        validate_plan(raw, self.robot_id, self.map_version)
        if self.pose is None or self.pose.validity in (INVALID, STALE):
            raise PlanRejected("no valid pose for this robot")
        self.plan = raw
        self._waypoint = 0
        self._plan_start = now
        self.state = READY
        self.reason = "plan validated"
        return raw["plan_id"]

    def arm(self, now):
        if self.state == E_STOP_LATCHED:
            raise RuntimeError("ESTOP is latched; reset it first")
        if self.plan is None:
            raise RuntimeError("arm needs a validated plan")
        if self.pose is None or self.pose.validity in (INVALID, STALE):
            raise RuntimeError("arm needs a valid pose")
        self.state = RUNNING
        self.reason = "running"
        self._plan_start = now

    def jog(self, linear_m_s, angular_m_s, now):
        """Operator jog without a plan; the same state rules still apply."""

        if self.state == E_STOP_LATCHED:
            raise RuntimeError("ESTOP is latched; reset it first")
        if self.pose is None or self.pose.validity in (INVALID, STALE):
            raise RuntimeError("jog needs a valid pose")
        if not (_finite(linear_m_s) and _finite(angular_m_s)):
            raise ValueError("velocity values must be finite")
        self._manual = (
            max(-self.max_speed_m_s, min(self.max_speed_m_s, linear_m_s)),
            max(-self.max_yaw_rad_s, min(self.max_yaw_rad_s, angular_m_s)),
        )
        self.state = RUNNING
        self.reason = "operator jog"
        self._plan_start = now

    def disarm(self):
        if self.state == E_STOP_LATCHED:
            raise RuntimeError("ESTOP is latched; reset it first")
        self.plan = None
        self._manual = None
        self._waypoint = 0
        self.state = DISARMED
        self.reason = "operator disarm"
        return self.state

    def hold(self, reason="operator hold", now=None):
        if self.state in (RUNNING, READY):
            self.state = HOLDING
            self.reason = reason
        return self.state

    def resume(self, now):
        if self.state != HOLDING:
            raise RuntimeError(f"cannot resume from {self.state}")
        if self.pose is None or self.pose.validity in (INVALID, STALE):
            raise RuntimeError("resume needs a valid pose")
        self.state = RUNNING if (self.plan or self._manual) else READY
        self.reason = "resumed"
        return self.state

    def estop(self):
        self.state = E_STOP_LATCHED
        self.reason = "emergency stop"
        return self.state

    def reset_estop(self):
        if self.state != E_STOP_LATCHED:
            raise RuntimeError("ESTOP is not latched")
        self.state = IDLE if not self.plan else READY
        self.reason = "estop reset; rover is unarmed"
        return self.state

    def fault(self, reason):
        self._manual = None
        self.state = FAULT
        self.reason = reason
        return self.state

    def clear_fault(self, now):
        if self.state != FAULT:
            raise RuntimeError("no fault to clear")
        self.state = IDLE if self.plan is None else READY
        self.reason = "fault cleared"
        return self.state

    # -- output -----------------------------------------------------------
    def command(self, now):
        """Return one chassis command, or None when the rover must not move."""

        if self.state != RUNNING:
            return None
        if self.pose is None or self.pose.validity in (INVALID, STALE):
            self.hold("pose is not valid", now)
            return None

        if self.plan is None:
            if self._manual is None:
                return None
            linear, angular = self._manual
            return {
                "robot_id": self.robot_id,
                "linear_m_s": round(linear, 3),
                "angular_rad_s": round(angular, 3),
                "plan_id": "",
                "waypoint_index": 0,
                "done": False,
            }

        waypoints = self.plan["waypoints"]
        while self._waypoint < len(waypoints) - 1:
            waypoint = waypoints[self._waypoint]
            due = self._plan_start + waypoint["planned_tick"] * TICK_MS / 1000.0
            if now < due:
                break
            self._waypoint += 1

        target = waypoints[self._waypoint]
        dx = target["x_m"] - self.pose.x_m
        dy = target["y_m"] - self.pose.y_m
        distance = math.hypot(dx, dy)
        if distance <= self.arrive_m and self._waypoint == len(waypoints) - 1:
            self.state = IDLE
            self.reason = "plan complete"
            return {"robot_id": self.robot_id, "linear_m_s": 0.0,
                    "angular_rad_s": 0.0, "plan_id": self.plan["plan_id"],
                    "waypoint_index": self._waypoint, "done": True}

        heading = math.atan2(dy, dx)
        error = (heading - self.pose.theta_rad + math.pi) % (2 * math.pi) - math.pi
        angular = max(-self.max_yaw_rad_s, min(self.max_yaw_rad_s, 2.0 * error))
        if abs(error) > TURN_ALIGN_RAD:
            linear = 0.0
        else:
            linear = min(self.max_speed_m_s, max(0.05, 1.2 * distance))
        return {
            "robot_id": self.robot_id,
            "linear_m_s": round(linear, 3),
            "angular_rad_s": round(angular, 3),
            "plan_id": self.plan["plan_id"],
            "waypoint_index": self._waypoint,
            "done": False,
        }

    def status(self):
        return {
            "robot_id": self.robot_id,
            "state": self.state,
            "esp32_state": ESP32_STATE[self.state],
            "reason": self.reason,
            "session_id": self.session_id,
            "plan_id": self.plan["plan_id"] if self.plan else "",
            "manual": self._manual is not None,
            "waypoint_index": self._waypoint,
            "pose": self.pose.as_dict() if self.pose else None,
        }
