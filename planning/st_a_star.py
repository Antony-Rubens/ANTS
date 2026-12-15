"""
Space-Time A* over the topometric map.

The search state is (node_id, tick). Waiting is an explicit action, so a rover
can idle to let another rover pass. Constraints come from CBS in two forms:

- vertex constraints: (node_id, tick) may not be occupied
- edge constraints: (from_node, to_node, start_tick, end_tick) may not be
  traversed in that direction by an interval that overlaps [start, end)

Edge intervals matter because edges are weighted: a 4-cell edge takes 80 ticks,
so blocking a single tick would not stop a later rover entering the same edge
while it is still occupied.

Travel times differ per edge, therefore a solution is a list of
(node_id, tick) waypoints, not one node per tick.
"""

from dataclasses import dataclass
import heapq

from .maps import MapError
from .plans import INVALID_INPUT, NO_PATH, SUCCESS

# Reported project setting. The effective horizon adapts upwards because
# waiting for other rovers can exceed 200 ticks. One 0.15 m cell costs 6 ticks
# at 0.25 m/s, so 200 ticks covers about 5 m (the arena is 2.55 m long).
REPORTED_HORIZON_TICKS = 200
MIN_HORIZON_TICKS = 200
HORIZON_SLACK_TICKS = 200
MAX_EXPANSIONS = 200_000


@dataclass
class SearchResult:
    status: str
    path: tuple = ()  # ((node_id, tick), ...) including the start
    expansions: int = 0
    reason: str = ""
    horizon: int = 0

    @property
    def cost(self):
        """Arrival tick minus start tick; waiting is part of the cost."""

        return self.path[-1][1] - self.path[0][1] if self.path else 0

    @property
    def goal_node(self):
        return self.path[-1][0] if self.path else None


def _edge_blocked(edge_constraints, from_node, to_node, start, end):
    for a, b, reserved_start, reserved_end in edge_constraints:
        if a == from_node and b == to_node:
            if start < reserved_end and reserved_start < end:
                return True
    return False


def effective_horizon(distances, start, requested=None):
    """Use the requested horizon, or a length-aware one when none is given."""

    if requested is not None:
        return int(requested)
    shortest = distances.get(start)
    if shortest is None:
        return MIN_HORIZON_TICKS
    return max(MIN_HORIZON_TICKS, shortest * 3 + HORIZON_SLACK_TICKS)


def space_time_a_star(
    arena,
    start,
    goal,
    start_tick=0,
    horizon=None,
    vertex_constraints=(),
    edge_constraints=(),
    static_blocked=(),
):
    """Plan one robot from ``start`` to ``goal`` without time conflicts."""

    if arena is None or start is None or goal is None:
        return SearchResult(INVALID_INPUT, reason="missing map, start or goal")

    try:
        arena.node(start)
        arena.node(goal)
    except MapError as exc:
        return SearchResult(INVALID_INPUT, reason=str(exc))

    if start_tick < 0:
        return SearchResult(INVALID_INPUT, reason="negative start tick")

    blocked_nodes = set(static_blocked)
    if start in blocked_nodes or goal in blocked_nodes:
        return SearchResult(NO_PATH, reason="start or goal is blocked")

    vertex_constraints = set(vertex_constraints)
    edge_constraints = tuple(edge_constraints)

    if (start, start_tick) in vertex_constraints:
        return SearchResult(NO_PATH, reason="start is unavailable at start tick")

    # Consistent lower bound: free-space travel time from a node to the goal.
    distances = arena.dijkstra(goal)
    if distances.get(start) is None:
        return SearchResult(NO_PATH, reason="goal is unreachable")

    horizon = effective_horizon(distances, start, horizon)
    if horizon <= 0:
        return SearchResult(INVALID_INPUT, reason="horizon must be positive")

    def heuristic(node_id):
        return distances.get(node_id, float("inf"))

    last_tick = start_tick + horizon

    best = {(start, start_tick): start_tick}
    parent = {}
    queue = [(start_tick + heuristic(start), start_tick, 0, start)]
    counter = 0
    expansions = 0

    while queue:
        _f, tick, _order, node_id = heapq.heappop(queue)

        if node_id == goal:
            path = [(node_id, tick)]
            state = (node_id, tick)
            while state in parent:
                state = parent[state]
                path.append(state)
            path.reverse()
            return SearchResult(
                SUCCESS, tuple(path), expansions=expansions, horizon=horizon
            )

        if best.get((node_id, tick), float("inf")) < tick:
            continue

        expansions += 1
        if expansions > MAX_EXPANSIONS:
            return SearchResult(
                NO_PATH,
                reason="search expansion limit reached",
                expansions=expansions,
                horizon=horizon,
            )

        # Wait action: a rover may hold its node for one tick.
        wait_tick = tick + 1
        if wait_tick <= last_tick:
            if (node_id, wait_tick) not in vertex_constraints:
                _relax(best, parent, queue, node_id, tick, node_id, wait_tick, heuristic, counter)
                counter += 1

        for neighbour, travel_ticks, _zone in arena.neighbours(node_id):
            if neighbour in blocked_nodes:
                continue
            arrive = tick + travel_ticks
            if arrive > last_tick:
                continue
            if (neighbour, arrive) in vertex_constraints:
                continue
            if _edge_blocked(edge_constraints, node_id, neighbour, tick, arrive):
                continue
            _relax(best, parent, queue, node_id, tick, neighbour, arrive, heuristic, counter)
            counter += 1

    return SearchResult(
        NO_PATH,
        reason="no route within horizon",
        expansions=expansions,
        horizon=horizon,
    )


def _relax(best, parent, queue, from_node, from_tick, to_node, to_tick, heuristic, counter):
    state = (to_node, to_tick)
    if to_tick >= best.get(state, float("inf")):
        return
    estimate = heuristic(to_node)
    if estimate == float("inf"):
        return
    best[state] = to_tick
    parent[state] = (from_node, from_tick)
    heapq.heappush(queue, (to_tick + estimate, to_tick, counter, to_node))


def path_to_waypoints(arena, path):
    """Convert (node_id, tick) pairs into waypoints with world coordinates."""

    from .plans import Waypoint

    waypoints = []
    for node_id, tick in path:
        node = arena.node(node_id)
        waypoints.append(
            Waypoint(x_m=node.x_m, y_m=node.y_m, node_id=node_id, planned_tick=tick)
        )
    return waypoints


def path_zones(arena, path):
    """Zone ids used by a path, in order, with the tick each one is entered."""

    zones = []
    for (a, _ta), (b, tb) in zip(path, path[1:]):
        if a == b:
            continue
        zones.append((arena.zone_of(a, b), tb))
    return zones


def path_edge_constraints(path):
    """Interval edge constraints that block both directions of a path."""

    constraints = []
    for (a, ta), (b, tb) in zip(path, path[1:]):
        if a == b:
            continue
        constraints.append((a, b, ta, tb))
        constraints.append((b, a, ta, tb))
    return constraints
