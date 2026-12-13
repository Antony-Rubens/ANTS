"""
Hungarian task allocation.

Cost is the documented one:

    C(i, j) = Dijkstra travel time from rover i's start node to the task pickup
              + Dijkstra travel time from pickup to drop-off
              + one dwell tick per task

The unit is ticks. Nothing else enters the cost. The battery model and the
priority rules are still open inputs from Team A (A-5.2-1, A-5.2-2), so a task
keeps its ``priority`` value for the record, but the cost ignores it. No
battery-aware allocation is claimed.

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

REASON_COST = "cost = travel to pickup + pickup to drop-off + dwell"

# Re-allocation (input A-5.2-3). A task may move at most this many times before
# it is failed, which stops two rovers from trading the same task forever.
MAX_MOVES_PER_TASK = 2
REASON_FAULT = "owner faulted"
REASON_MOVE_LIMIT = "re-allocation limit reached"
REASON_COMPLETION = "assigned when a task completed"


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
    base_ticks: int = 0

    def as_dict(self):
        return {
            "robot_id": self.robot_id,
            "task_id": self.task_id,
            "cost_ticks": self.cost_ticks,
            "base_ticks": self.base_ticks,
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


def cost_breakdown(arena, start_node, task, dwell=DWELL_TICKS):
    """Return the cost terms for one rover/task pair.

    ``feasible`` is False when the map has no route to the pickup or from the
    pickup to the drop-off.
    """

    terms = {
        "base_ticks": INFEASIBLE_COST,
        "travel_ticks": 0,
        "feasible": False,
    }

    try:
        arena.node(start_node)
        arena.node(task.pickup_node)
        arena.node(task.dropoff_node)
    except Exception:
        return terms

    to_pickup = arena.dijkstra(start_node).get(task.pickup_node)
    if to_pickup is None:
        return terms

    to_drop = arena.dijkstra(task.pickup_node).get(task.dropoff_node)
    if to_drop is None:
        return terms

    base = to_pickup + to_drop + dwell
    terms["travel_ticks"] = to_pickup + to_drop
    terms["base_ticks"] = base
    terms["cost_ticks"] = base
    terms["feasible"] = True
    return terms


def task_cost(arena, start_node, task, dwell=DWELL_TICKS):
    """Cost in ticks for one rover/task pair, or INFEASIBLE_COST."""

    terms = cost_breakdown(arena, start_node, task, dwell=dwell)
    return terms["cost_ticks"] if terms["feasible"] else INFEASIBLE_COST


def build_cost_matrix(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS):
    return [
        [
            task_cost(arena, rover_start_nodes[robot], task, dwell)
            for task in tasks
        ]
        for robot in rover_start_nodes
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
        terms = cost_breakdown(arena, rover_start_nodes[robot], task, dwell)
        assignments.append(
            Assignment(
                robot_id=robot,
                task_id=task.task_id,
                cost_ticks=int(cost),
                base_ticks=terms["base_ticks"],
                reason=REASON_COST,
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


@dataclass(frozen=True)
class ReallocationMove:
    task_id: str
    from_robot: str
    to_robot: str
    cost_ticks: int
    reason: str

    def as_dict(self):
        return {
            "task_id": self.task_id,
            "from_robot": self.from_robot,
            "to_robot": self.to_robot,
            "cost_ticks": self.cost_ticks,
            "reason": self.reason,
        }


@dataclass
class ReallocationResult:
    moves: list = field(default_factory=list)
    unassigned_tasks: list = field(default_factory=list)
    reason: str = ""

    @property
    def complete(self):
        return not self.unassigned_tasks

    def as_dict(self):
        return {
            "complete": self.complete,
            "moves": [move.as_dict() for move in self.moves],
            "unassigned_tasks": list(self.unassigned_tasks),
            "reason": self.reason,
        }


def reallocation_moves(
    arena,
    task_owners,
    rover_start_nodes,
    tasks,
    faulted=(),
    moves_by_task=None,
    max_moves_per_task=MAX_MOVES_PER_TASK,
):
    """Move tasks away from faulted rovers to free rovers.

    This is the bounded rule for input A-5.2-3: only a fault moves a task, a
    task moves at most ``max_moves_per_task`` times, and a task that cannot get
    a safe rover is reported, not silently kept on the faulted rover.
    """

    faulted = set(faulted)
    moves_by_task = dict(moves_by_task or {})
    owners = dict(task_owners)
    moving = []
    blocked = []

    for task in tasks:
        owner = owners.get(task.task_id, "")
        if owner not in faulted:
            continue
        if moves_by_task.get(task.task_id, 0) >= max_moves_per_task:
            blocked.append(task.task_id)
            continue
        moving.append(task)

    if not moving:
        reason = ""
        if blocked:
            reason = f"{REASON_MOVE_LIMIT}: " + ", ".join(sorted(blocked))
        return ReallocationResult(
            unassigned_tasks=sorted(blocked), reason=reason
        )

    moving_ids = {task.task_id for task in moving}
    busy = {
        owner for task_id, owner in owners.items() if task_id not in moving_ids
    }
    free = {
        robot: node
        for robot, node in rover_start_nodes.items()
        if robot not in busy and robot not in faulted
    }
    if not free:
        return ReallocationResult(
            unassigned_tasks=sorted(task.task_id for task in moving) + sorted(blocked),
            reason="no free rover for re-allocation",
        )

    allocation = allocate(arena, free, moving)
    moves = [
        ReallocationMove(
            task_id=assignment.task_id,
            from_robot=owners.get(assignment.task_id, ""),
            to_robot=assignment.robot_id,
            cost_ticks=assignment.cost_ticks,
            reason=REASON_FAULT,
        )
        for assignment in allocation.assignments
    ]
    moved = {move.task_id for move in moves}
    unassigned = sorted(
        set(blocked) | {task.task_id for task in moving if task.task_id not in moved}
    )
    reason = ""
    if unassigned:
        reason = allocation.reason or "some tasks found no safe free rover"
    return ReallocationResult(moves=moves, unassigned_tasks=unassigned, reason=reason)


@dataclass
class CompletionResult:
    kept: dict = field(default_factory=dict)
    moves: list = field(default_factory=list)
    unassigned_tasks: list = field(default_factory=list)
    idle_robots: list = field(default_factory=list)
    reason: str = ""

    @property
    def complete(self):
        return not self.unassigned_tasks

    @property
    def churn(self):
        """Moves that take a task away from a rover that still holds it."""

        return [move for move in self.moves if move.from_robot]

    def as_dict(self):
        return {
            "complete": self.complete,
            "kept": dict(self.kept),
            "moves": [move.as_dict() for move in self.moves],
            "unassigned_tasks": list(self.unassigned_tasks),
            "idle_robots": list(self.idle_robots),
            "reason": self.reason,
        }


def recompute_on_completion(
    arena,
    task_owners,
    rover_start_nodes,
    remaining_tasks,
):
    """Recompute the allocation after one or more tasks complete.

    An owner keeps its unfinished task. Only rovers that own no remaining task
    get new work. So a completion never moves a task between busy rovers. That
    is the no-churn rule for the re-allocation input A-5.2-3.

    ``task_owners`` is the owner map before completion. A task that is no
    longer in ``remaining_tasks`` is treated as done.
    """

    if arena is None:
        return CompletionResult(
            unassigned_tasks=[t.task_id for t in remaining_tasks],
            reason="missing map",
        )

    owners = dict(task_owners)
    kept = {}
    pending = []
    for task in remaining_tasks:
        owner = owners.get(task.task_id, "")
        if owner and owner in rover_start_nodes:
            cost = task_cost(arena, rover_start_nodes[owner], task)
            if cost < INFEASIBLE_COST:
                kept[task.task_id] = owner
                continue
        pending.append(task)

    busy = set(kept.values())
    free = {
        robot: node
        for robot, node in rover_start_nodes.items()
        if robot not in busy
    }

    if not pending:
        return CompletionResult(
            kept=kept,
            idle_robots=sorted(free),
            reason="no tasks to assign",
        )
    if not free:
        return CompletionResult(
            kept=kept,
            unassigned_tasks=[task.task_id for task in pending],
            reason="no free rover for the remaining tasks",
        )

    allocation = allocate(arena, free, pending)
    moves = [
        ReallocationMove(
            task_id=assignment.task_id,
            from_robot="",
            to_robot=assignment.robot_id,
            cost_ticks=assignment.cost_ticks,
            reason=REASON_COMPLETION,
        )
        for assignment in allocation.assignments
    ]
    moved = {move.task_id for move in moves}
    unassigned = sorted(
        {task.task_id for task in pending if task.task_id not in moved}
    )
    reason = ""
    if unassigned:
        reason = allocation.reason or "some tasks found no free rover"
    return CompletionResult(
        kept=kept,
        moves=moves,
        unassigned_tasks=unassigned,
        idle_robots=sorted(robot for robot in free if robot not in {m.to_robot for m in moves}),
        reason=reason,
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
