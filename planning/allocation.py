"""
Hungarian task allocation.

Cost is the documented one: C(i, j) = Dijkstra travel time from rover i's start
node to the task pickup plus pickup to drop-off, plus one dwell tick per task.
The unit is ticks. Battery-aware or distance-plus-battery cost is NOT
implemented.

SciPy's ``linear_sum_assignment`` does the assignment. Infeasible pairs get a
large finite cost so SciPy can still build a full matrix, and any pair that is
assigned at that cost is reported as unassigned with a reason.
"""

from dataclasses import dataclass, field

from .maps import DWELL_TICKS

INFEASIBLE_COST = 10 ** 9

SUCCESS = "SUCCESS"
INVALID_INPUT = "INVALID_INPUT"
NO_ROUTE = "NO_ROUTE"


@dataclass(frozen=True)
class Task:
    task_id: str
    pickup_node: str
    dropoff_node: str
    priority: int = 0

    def as_dict(self):
        return {
            "task_id": self.task_id,
            "pickup_node": self.pickup_node,
            "dropoff_node": self.dropoff_node,
            "priority": self.priority,
        }


@dataclass(frozen=True)
class Assignment:
    robot_id: str
    task_id: str
    cost_ticks: int
    reason: str

    def as_dict(self):
        return {
            "robot_id": self.robot_id,
            "task_id": self.task_id,
            "cost_ticks": self.cost_ticks,
            "reason": self.reason,
        }


@dataclass
class AllocationResult:
    status: str
    assignments: list = field(default_factory=list)
    unassigned_tasks: list = field(default_factory=list)
    idle_robots: list = field(default_factory=list)
    reason: str = ""
    cost_matrix: list = field(default_factory=list)

    @property
    def total_cost_ticks(self):
        return sum(a.cost_ticks for a in self.assignments)

    def as_dict(self):
        return {
            "status": self.status,
            "assignments": [a.as_dict() for a in self.assignments],
            "unassigned_tasks": list(self.unassigned_tasks),
            "idle_robots": list(self.idle_robots),
            "reason": self.reason,
            "total_cost_ticks": self.total_cost_ticks,
        }


def task_cost(arena, start_node, task, dwell=DWELL_TICKS):
    """Ticks for rover travel to pickup, then pickup to drop-off, plus dwell."""

    try:
        arena.node(start_node)
        arena.node(task.pickup_node)
        arena.node(task.dropoff_node)
    except Exception:
        return INFEASIBLE_COST

    to_pickup = arena.dijkstra(start_node).get(task.pickup_node)
    if to_pickup is None:
        return INFEASIBLE_COST

    to_drop = arena.dijkstra(task.pickup_node).get(task.dropoff_node)
    if to_drop is None:
        return INFEASIBLE_COST

    return to_pickup + to_drop + dwell


def build_cost_matrix(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS):
    rovers = list(rover_start_nodes)
    return [
        [task_cost(arena, rover_start_nodes[robot], task, dwell) for task in tasks]
        for robot in rovers
    ]


def allocate(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS):
    """Assign tasks to rovers with the Hungarian algorithm."""

    if arena is None:
        return AllocationResult(INVALID_INPUT, reason="missing map")
    if not rover_start_nodes:
        return AllocationResult(
            INVALID_INPUT,
            unassigned_tasks=[t.task_id for t in tasks],
            reason="no rovers available",
        )
    if not tasks:
        return AllocationResult(
            SUCCESS,
            idle_robots=sorted(rover_start_nodes),
            reason="no tasks to assign",
        )

    rovers = list(rover_start_nodes)
    for robot, node in rover_start_nodes.items():
        try:
            arena.node(node)
        except Exception:
            return AllocationResult(
                INVALID_INPUT,
                unassigned_tasks=[t.task_id for t in tasks],
                reason=f"rover {robot} has an unknown start node {node}",
            )
    for task in tasks:
        for node in (task.pickup_node, task.dropoff_node):
            try:
                arena.node(node)
            except Exception:
                return AllocationResult(
                    INVALID_INPUT,
                    unassigned_tasks=[t.task_id for t in tasks],
                    reason=f"task {task.task_id} uses unknown node {node}",
                )

    matrix = build_cost_matrix(arena, rover_start_nodes, tasks, dwell)

    from scipy.optimize import linear_sum_assignment

    import numpy as np

    rows, cols = linear_sum_assignment(np.array(matrix, dtype=float))

    assigned_tasks = set()
    assignments = []
    for row, col in zip(rows, cols):
        cost = matrix[row][col]
        task = tasks[col]
        robot = rovers[row]
        if cost >= INFEASIBLE_COST:
            continue
        assignments.append(
            Assignment(
                robot_id=robot,
                task_id=task.task_id,
                cost_ticks=int(cost),
                reason="cost = travel to pickup + pickup to drop-off + dwell",
            )
        )
        assigned_tasks.add(task.task_id)

    unassigned = [t.task_id for t in tasks if t.task_id not in assigned_tasks]
    idle = [r for r in rovers if r not in {a.robot_id for a in assignments}]

    status = SUCCESS
    reason = ""
    if unassigned:
        status = NO_ROUTE
        reason = "at least one task has no reachable rover or no free rover"

    return AllocationResult(
        status=status,
        assignments=assignments,
        unassigned_tasks=unassigned,
        idle_robots=idle,
        reason=reason,
        cost_matrix=matrix,
    )


def brute_force_optimal_cost(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS):
    """Reference optimum for small instances. Used by the tests only."""

    from itertools import permutations

    rovers = list(rover_start_nodes)
    if not tasks or not rovers:
        return 0
    matrix = build_cost_matrix(arena, rover_start_nodes, tasks, dwell)
    best = None
    if len(rovers) <= len(tasks):
        for row_order in permutations(range(len(tasks)), len(rovers)):
            total = sum(matrix[i][j] for i, j in enumerate(row_order))
            best = total if best is None else min(best, total)
    else:
        for col_order in permutations(range(len(rovers)), len(tasks)):
            total = sum(matrix[i][j] for i, j in enumerate(col_order))
            best = total if best is None else min(best, total)
    return best
