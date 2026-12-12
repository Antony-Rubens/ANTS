"""
Hungarian task allocation.

Base cost is the documented one: C(i, j) = Dijkstra travel time from rover i's
start node to the task pickup plus pickup to drop-off, plus one dwell tick per
task. The unit is ticks.

Two extra terms are added with **stated defaults**, because Team A has not yet
supplied the real values (see docs/TEAM_B_INPUTS_FROM_TEAM_A.md, items
A-5.2-1 and A-5.2-2). Both terms are tick equivalents, so the objective stays
in one unit:

- Battery: a rover must keep enough charge to finish the task and reach a
  charger. A pair below that reserve is infeasible. A rover that finishes
  below ``LOW_BATTERY_PERCENT`` pays a penalty of up to
  ``BATTERY_PENALTY_TICKS``, so a healthier rover wins a close call.
- Priority: a higher-priority task gets a discount of up to
  ``MAX_PRIORITY_LEVEL`` x ``PRIORITY_DISCOUNT_TICKS``. When there are more
  tasks than rovers, this is what makes the urgent task the one that gets a
  rover.

Defaults in use (replace when Team A answers):

======================  ==============================================
Battery unit            percent, 0..100
Use per task leg        0.35 % per metre (0.0175 % per tick)
Reserve kept           10 %
Low battery limit       40 %
Charger nodes           N-1-0 (one corner charger)
Max battery penalty     40 ticks
Priority range          0..3, 1 level = 30 ticks discount
======================  ==============================================

SciPy's ``linear_sum_assignment`` does the assignment. Infeasible pairs get a
large finite cost so SciPy can still build a full matrix, and any pair that is
assigned at that cost is reported as unassigned with a reason.
"""

from dataclasses import dataclass, field

from .maps import DWELL_TICKS, TICKS_PER_M

INFEASIBLE_COST = 10 ** 9

SUCCESS = "SUCCESS"
INVALID_INPUT = "INVALID_INPUT"
NO_ROUTE = "NO_ROUTE"

# -- stated defaults, pending Team A (A-5.2-1, A-5.2-2) --------------------

BATTERY_UNIT = "percent"
BATTERY_PERCENT_PER_M = 0.35
BATTERY_PERCENT_PER_TICK = BATTERY_PERCENT_PER_M / TICKS_PER_M
BATTERY_RESERVE_PERCENT = 10.0
LOW_BATTERY_PERCENT = 40.0
CHARGER_NODES = ("N-1-0",)
BATTERY_PENALTY_TICKS = 40

PRIORITY_DISCOUNT_TICKS = 30
MAX_PRIORITY_LEVEL = 3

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
    battery_penalty_ticks: int = 0
    priority_discount_ticks: int = 0
    battery_after_percent: float = None

    def as_dict(self):
        return {
            "robot_id": self.robot_id,
            "task_id": self.task_id,
            "cost_ticks": self.cost_ticks,
            "base_ticks": self.base_ticks,
            "battery_penalty_ticks": self.battery_penalty_ticks,
            "priority_discount_ticks": self.priority_discount_ticks,
            "battery_after_percent": self.battery_after_percent,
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


def _charger_return_ticks(arena, node_id, charger_nodes):
    distances = arena.dijkstra(node_id)
    hops = [distances[c] for c in charger_nodes if distances.get(c) is not None]
    return min(hops) if hops else 0


def battery_penalty_ticks(battery_after_percent):
    """Penalty in ticks for finishing a task with a low battery."""

    if battery_after_percent is None:
        return 0
    span = LOW_BATTERY_PERCENT - BATTERY_RESERVE_PERCENT
    if span <= 0:
        return 0
    shortfall = LOW_BATTERY_PERCENT - battery_after_percent
    if shortfall <= 0:
        return 0
    return int(round(min(1.0, shortfall / span) * BATTERY_PENALTY_TICKS))


def priority_discount_ticks(priority):
    """Discount in ticks for a high-priority task."""

    level = max(0, min(int(priority or 0), MAX_PRIORITY_LEVEL))
    return level * PRIORITY_DISCOUNT_TICKS


def cost_breakdown(arena, start_node, task, dwell=DWELL_TICKS,
                   battery_percent=None, charger_nodes=CHARGER_NODES):
    """Return every cost term for one rover/task pair.

    ``feasible`` is False when the map has no route or the rover cannot finish
    the task and reach a charger while keeping the reserve.
    """

    terms = {
        "base_ticks": INFEASIBLE_COST,
        "travel_ticks": 0,
        "battery_penalty_ticks": 0,
        "priority_discount_ticks": priority_discount_ticks(task.priority),
        "battery_after_percent": None,
        "battery_required_percent": None,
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

    if battery_percent is not None:
        return_ticks = _charger_return_ticks(arena, task.dropoff_node, charger_nodes)
        required = (base + return_ticks) * BATTERY_PERCENT_PER_TICK
        terms["battery_required_percent"] = round(required, 3)
        terms["battery_after_percent"] = round(battery_percent - base * BATTERY_PERCENT_PER_TICK, 3)
        if battery_percent - required < BATTERY_RESERVE_PERCENT:
            return terms
        terms["battery_penalty_ticks"] = battery_penalty_ticks(terms["battery_after_percent"])

    objective = (
        base
        + terms["battery_penalty_ticks"]
        - terms["priority_discount_ticks"]
    )
    terms["cost_ticks"] = max(0, int(objective))
    terms["feasible"] = True
    return terms


def task_cost(arena, start_node, task, dwell=DWELL_TICKS,
              battery_percent=None, charger_nodes=CHARGER_NODES):
    """Objective ticks for one rover/task pair, or INFEASIBLE_COST."""

    terms = cost_breakdown(
        arena, start_node, task, dwell=dwell,
        battery_percent=battery_percent, charger_nodes=charger_nodes,
    )
    return terms["cost_ticks"] if terms["feasible"] else INFEASIBLE_COST


def build_cost_matrix(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS,
                      battery_percent=None):
    rovers = list(rover_start_nodes)
    battery_percent = battery_percent or {}
    return [
        [
            task_cost(
                arena, rover_start_nodes[robot], task, dwell,
                battery_percent=battery_percent.get(robot),
            )
            for task in tasks
        ]
        for robot in rovers
    ]


def _battery_error(rover_start_nodes, battery_percent):
    if battery_percent is None:
        return ""
    for robot, value in battery_percent.items():
        if robot not in rover_start_nodes:
            return f"battery given for unknown rover {robot}"
        if value is None or not (0.0 <= float(value) <= 100.0):
            return f"rover {robot} has a battery outside 0..100"
    return ""


def allocate(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS,
             battery_percent=None):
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

    battery_error = _battery_error(rover_start_nodes, battery_percent)
    if battery_error:
        return AllocationResult(
            INVALID_INPUT,
            unassigned_tasks=[t.task_id for t in tasks],
            reason=battery_error,
        )

    matrix = build_cost_matrix(
        arena, rover_start_nodes, tasks, dwell, battery_percent=battery_percent
    )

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
        terms = cost_breakdown(
            arena, rover_start_nodes[robot], task, dwell,
            battery_percent=(battery_percent or {}).get(robot),
        )
        assignments.append(
            Assignment(
                robot_id=robot,
                task_id=task.task_id,
                cost_ticks=int(cost),
                base_ticks=terms["base_ticks"],
                battery_penalty_ticks=terms["battery_penalty_ticks"],
                priority_discount_ticks=terms["priority_discount_ticks"],
                battery_after_percent=terms["battery_after_percent"],
                reason=(
                    "cost = travel to pickup + pickup to drop-off + dwell"
                    " + battery penalty - priority discount"
                ),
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
    battery_percent=None,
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

    batteries = None
    if battery_percent is not None:
        batteries = {
            robot: battery_percent[robot]
            for robot in free
            if robot in battery_percent
        }

    allocation = allocate(arena, free, moving, battery_percent=batteries)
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
    battery_percent=None,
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
    batteries = battery_percent or {}
    kept = {}
    pending = []
    for task in remaining_tasks:
        owner = owners.get(task.task_id, "")
        if owner and owner in rover_start_nodes:
            cost = task_cost(
                arena,
                rover_start_nodes[owner],
                task,
                battery_percent=batteries.get(owner),
            )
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

    allocation = allocate(
        arena,
        free,
        pending,
        battery_percent={
            robot: batteries[robot] for robot in free if robot in batteries
        },
    )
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


def brute_force_optimal_cost(arena, rover_start_nodes, tasks, dwell=DWELL_TICKS,
                             battery_percent=None):
    """Reference optimum for small instances. Used by the tests only."""

    from itertools import permutations

    rovers = list(rover_start_nodes)
    if not tasks or not rovers:
        return 0
    matrix = build_cost_matrix(
        arena, rover_start_nodes, tasks, dwell, battery_percent=battery_percent
    )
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
