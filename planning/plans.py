"""
ANTS planning data contracts.

These types are the shared boundary between the planner (Team B) and the
execution manager / Digital Twin. Field names mirror the integration contract
in the project documents: plan_id, map_version, robot_id, task_id, status,
ordered waypoints and planner metadata.
"""

from dataclasses import dataclass, field
import uuid


# Plan statuses. A plan that is not SUCCESS is never executable.
SUCCESS = "SUCCESS"
NO_PATH = "NO_PATH"
TIMEOUT = "TIMEOUT"
INVALID_INPUT = "INVALID_INPUT"

PLAN_STATUSES = (SUCCESS, NO_PATH, TIMEOUT, INVALID_INPUT)


@dataclass(frozen=True)
class Waypoint:
    """One time-ordered point on a plan."""

    x_m: float
    y_m: float
    node_id: str
    planned_tick: int

    def as_dict(self):
        return {
            "x_m": self.x_m,
            "y_m": self.y_m,
            "node_id": self.node_id,
            "planned_tick": self.planned_tick,
        }


@dataclass
class Plan:
    """A versioned route for one task and one rover."""

    robot_id: str
    task_id: str
    status: str
    map_version: str
    plan_id: str = ""
    waypoints: list = field(default_factory=list)
    metadata: dict = field(default_factory=dict)

    def __post_init__(self):
        if self.status not in PLAN_STATUSES:
            raise ValueError("Invalid plan status")
        # Every plan carries its own identity so a replan never aliases an
        # older route that the execution manager may still be holding.
        if not self.plan_id:
            self.plan_id = f"plan-{uuid.uuid4().hex[:12]}"

    @property
    def executable(self):
        """Only a SUCCESS plan with at least one waypoint may be executed."""

        return self.status == SUCCESS and len(self.waypoints) > 0

    @property
    def end_tick(self):
        return self.waypoints[-1].planned_tick if self.waypoints else 0

    def as_dict(self):
        return {
            "plan_id": self.plan_id,
            "map_version": self.map_version,
            "robot_id": self.robot_id,
            "task_id": self.task_id,
            "status": self.status,
            "waypoints": [waypoint.as_dict() for waypoint in self.waypoints],
            "metadata": dict(self.metadata),
        }


def empty_plan(robot_id, task_id, map_version, status, reason, **metadata):
    """Build a non-executable plan for a failed planning attempt."""

    if status == SUCCESS:
        raise ValueError("A SUCCESS plan needs waypoints")

    metadata = dict(metadata)
    metadata["reason"] = reason

    return Plan(
        robot_id=robot_id,
        task_id=task_id,
        status=status,
        map_version=map_version,
        metadata=metadata,
    )
