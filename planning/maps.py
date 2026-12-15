"""
ANTS arena maps.

The Phase I map code was reported but is not present in the repository, so this
module rebuilds the documented arena from the 11 x 17 cell layout and states
every assumption explicitly. The counts are asserted by the tests:

- grid map: 75 free cells (walkable nodes) in an 11 column x 17 row arena
- topometric map: 27 nodes and 32 edges

Layout assumptions (must be confirmed by both teams before integration):

- Cell pitch 0.15 m, arena 1.65 m x 2.55 m (about 1.7 m x 2.5 m), origin at
  one arena corner, as the Zeroth review proposes.
- +X along the long side is NOT used: +X runs along the 11-cell (1.65 m) side
  and +Y along the 17-cell (2.55 m) side, matching the node coordinates here.
- Three vertical aisles at x = 1, 5, 9 (full 0..16 length) and four horizontal
  cross aisles at y = 1, 5, 9, 13 spanning x = 1..9.
- Topometric nodes are corridor ends, aisle intersections and nine station
  cells. All other free cells are ordinary corridor cells.

Tick semantics: one tick is 100 ms and a rover travels at 0.25 m/s, so one
0.15 m cell costs 6 ticks (0.15 m / 0.25 m/s = 0.6 s). An edge travel time is
therefore ``cells * TICKS_PER_CELL`` and differs from edge to edge. Do not
assume that one node equals one tick.
"""

from dataclasses import dataclass
import heapq


MAP_VERSION = "ants-arena-v1"

CELL_PITCH_M = 0.15  # Zeroth review: about 0.15 m cells
GRID_COLS = 11
GRID_ROWS = 17

TICK_MS = 100
ROVER_SPEED_M_S = 0.25  # Zeroth review: speed limit about 0.25 m/s
TICKS_PER_M = 40  # 0.25 m/s at 100 ms per tick
TICKS_PER_CELL = 6  # 0.15 m / 0.25 m/s = 0.6 s at 100 ms per tick
DWELL_TICKS = 1

VERTICAL_AISLES = (1, 5, 9)
HORIZONTAL_AISLES = (1, 5, 9, 13)
HORIZONTAL_SPAN = range(1, 10)  # x = 1..9, keeps the arena at 75 free cells

# Nine station cells that split corridor edges. They are ordinary aisle cells,
# used as pickup/drop-off points. None may sit on an intersection row.
STATION_CELLS = (
    (1, 2),
    (1, 6),
    (1, 11),
    (5, 3),
    (5, 7),
    (5, 15),
    (9, 4),
    (9, 10),
    (9, 14),
)

INTERSECTION_ZONE_PREFIX = "zone-int"
CORRIDOR_ZONE_PREFIX = "zone-cor"
STATION_ZONE_PREFIX = "zone-station"
GRID_ZONE_PREFIX = "zone-grid"


class MapError(ValueError):
    """Raised when a map cannot be built or a node is not walkable."""


@dataclass(frozen=True)
class Node:
    node_id: str
    x_m: float
    y_m: float
    kind: str  # "endpoint" | "intersection" | "station"

    def as_dict(self):
        return {
            "node_id": self.node_id,
            "x_m": self.x_m,
            "y_m": self.y_m,
            "kind": self.kind,
        }


@dataclass(frozen=True)
class Edge:
    a: str
    b: str
    travel_ticks: int
    zone_id: str
    cell_count: int

    def other(self, node_id):
        return self.b if node_id == self.a else self.a

    def as_dict(self):
        return {
            "a": self.a,
            "b": self.b,
            "travel_ticks": self.travel_ticks,
            "zone_id": self.zone_id,
            "cell_count": self.cell_count,
        }


def free_cells():
    """Return the walkable grid cells as (x, y) tuples."""

    cells = set()
    for x in VERTICAL_AISLES:
        for y in range(GRID_ROWS):
            cells.add((x, y))
    for y in HORIZONTAL_AISLES:
        for x in HORIZONTAL_SPAN:
            cells.add((x, y))
    return cells


def _neighbours(cell, cells):
    x, y = cell
    out = []
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        candidate = (x + dx, y + dy)
        if candidate in cells:
            out.append(candidate)
    return out


def node_id_for(cell):
    return f"N-{cell[0]}-{cell[1]}"


@dataclass
class GridMap:
    """Cell-level occupancy map used for the 75-node grid planner."""

    map_version: str
    cells: set
    obstacles: set

    @property
    def node_count(self):
        return len(self.cells)

    def neighbours(self, cell):
        return [c for c in _neighbours(cell, self.cells)]

    def as_dict(self):
        return {
            "map_version": self.map_version,
            "rows": GRID_ROWS,
            "cols": GRID_COLS,
            "cell_pitch_m": CELL_PITCH_M,
            "nodes": [[x, y] for x, y in sorted(self.cells)],
            "obstacles": [[x, y] for x, y in sorted(self.obstacles)],
        }


def build_grid_map():
    """Build the 75-node grid map and its obstacle cells."""

    cells = free_cells()
    obstacles = {
        (x, y)
        for x in range(GRID_COLS)
        for y in range(GRID_ROWS)
        if (x, y) not in cells
    }

    return GridMap(map_version=MAP_VERSION, cells=cells, obstacles=obstacles)


def build_grid_arena():
    """Present the 75-cell grid as a graph the planners can search.

    Every free cell is a node, every adjacent pair is a one-cell edge of
    ``TICKS_PER_CELL`` ticks, and every edge has its own exclusive zone. The
    planner code then runs unchanged on the grid and on the topometric graph,
    which is what the section 5.4 planner comparison needs. The node ids are
    the same ``N-x-y`` ids, so one scenario drives both maps.
    """

    cells = free_cells()
    nodes = {}
    for cell in sorted(cells):
        node_id = node_id_for(cell)
        nodes[node_id] = Node(
            node_id=node_id,
            x_m=cell[0] * CELL_PITCH_M,
            y_m=cell[1] * CELL_PITCH_M,
            kind="cell",
        )

    edges = []
    adjacency = {node_id: [] for node_id in nodes}
    seen = set()
    for cell in sorted(cells):
        for neighbour in _neighbours(cell, cells):
            a = node_id_for(cell)
            b = node_id_for(neighbour)
            pair = frozenset((a, b))
            if pair in seen:
                continue
            seen.add(pair)
            zone_id = f"{GRID_ZONE_PREFIX}-{'-'.join(sorted((a, b)))}"
            edges.append(
                Edge(
                    a=a,
                    b=b,
                    travel_ticks=TICKS_PER_CELL,
                    zone_id=zone_id,
                    cell_count=1,
                )
            )
            adjacency[a].append((b, TICKS_PER_CELL, zone_id))
            adjacency[b].append((a, TICKS_PER_CELL, zone_id))

    for node_id in adjacency:
        adjacency[node_id].sort()

    arena = ArenaMap(
        map_version=MAP_VERSION,
        nodes=nodes,
        edges=tuple(edges),
        adjacency_table=adjacency,
    )
    _check_connected(arena)
    return arena


@dataclass
class ArenaMap:
    """Topometric graph: named nodes, weighted edges and exclusive zones."""

    map_version: str
    nodes: dict
    edges: tuple
    adjacency_table: dict

    @property
    def node_count(self):
        return len(self.nodes)

    @property
    def edge_count(self):
        return len(self.edges)

    @property
    def stations(self):
        return tuple(n for n in self.nodes.values() if n.kind == "station")

    @property
    def intersections(self):
        return tuple(n for n in self.nodes.values() if n.kind == "intersection")

    def node(self, node_id):
        try:
            return self.nodes[node_id]
        except KeyError:
            raise MapError(f"Unknown node: {node_id}")

    def neighbours(self, node_id):
        """Return (neighbour_id, travel_ticks, zone_id) for one node."""

        try:
            return self.adjacency_table[node_id]
        except KeyError:
            raise MapError(f"Unknown node: {node_id}")

    def travel_ticks(self, a, b):
        for neighbour, ticks, _zone in self.neighbours(a):
            if neighbour == b:
                return ticks
        raise MapError(f"No edge between {a} and {b}")

    def zone_of(self, a, b):
        for neighbour, _ticks, zone in self.neighbours(a):
            if neighbour == b:
                return zone
        raise MapError(f"No edge between {a} and {b}")

    def dijkstra(self, source):
        """Travel time in ticks from one node to every reachable node."""

        self.node(source)
        best = {source: 0}
        queue = [(0, source)]
        while queue:
            cost, node_id = heapq.heappop(queue)
            if cost > best.get(node_id, float("inf")):
                continue
            for neighbour, ticks, _zone in self.neighbours(node_id):
                new_cost = cost + ticks
                if new_cost < best.get(neighbour, float("inf")):
                    best[neighbour] = new_cost
                    heapq.heappush(queue, (new_cost, neighbour))
        return best

    def nearest_node(self, x_m, y_m):
        """Closest topometric node to a world position in metres."""

        return min(
            self.nodes.values(),
            key=lambda n: (n.x_m - x_m) ** 2 + (n.y_m - y_m) ** 2,
        ).node_id

    def as_dict(self):
        return {
            "map_version": self.map_version,
            "tick_ms": TICK_MS,
            "cell_pitch_m": CELL_PITCH_M,
            "rover_speed_m_s": ROVER_SPEED_M_S,
            "ticks_per_cell": TICKS_PER_CELL,
            "ticks_per_m": TICKS_PER_M,
            "dwell_ticks": DWELL_TICKS,
            "nodes": [n.as_dict() for n in sorted(self.nodes.values(), key=lambda n: n.node_id)],
            "edges": [e.as_dict() for e in self.edges],
            "zones": sorted({e.zone_id for e in self.edges}),
        }


def _special_cells(cells):
    """Corridor ends and cells whose free degree is not 2."""

    special = set()
    for cell in cells:
        degree = len(_neighbours(cell, cells))
        if degree != 2:
            special.add(cell)
    return special


def _kind_for(cell, cells):
    if len(_neighbours(cell, cells)) > 2:
        return "intersection"
    return "endpoint"


def _zone_for_cell(cell, cells):
    x, y = cell
    if (x, y) in STATION_CELLS:
        return f"{STATION_ZONE_PREFIX}-{x}-{y}"
    if len(_neighbours(cell, cells)) > 2:
        return f"{INTERSECTION_ZONE_PREFIX}-{x}-{y}"
    return f"{CORRIDOR_ZONE_PREFIX}-{x}"


def _walk_corridor(cell, previous, cells, stop_cells=()):
    """Walk a straight corridor from ``cell`` until the next special node.

    ``cell`` is the first ordinary cell after a special node and ``previous``
    is that special node. The returned path holds the traversed ordinary cells
    plus the special cell that ends the corridor, so its length is the number
    of cells traversed from ``previous`` to the end node.

    Corridors in this layout are straight, so walking to the next special cell
    is enough; a curved corridor needs a different builder.
    """

    stops = set(stop_cells) | _special_cells(cells)

    path = [cell]
    previous_cell = previous
    current = cell
    while True:
        options = [c for c in _neighbours(current, cells) if c != previous_cell]
        if len(options) != 1:
            break
        next_cell = options[0]
        if next_cell in stops:
            path.append(next_cell)
            break
        path.append(next_cell)
        previous_cell, current = current, next_cell
    return path


def build_topometric_map():
    """Build the 27-node / 32-edge topometric graph."""

    cells = free_cells()
    stops = _special_cells(cells) | set(STATION_CELLS)
    special = stops

    nodes = {}
    for cell in sorted(special):
        kind = "station" if cell in STATION_CELLS else _kind_for(cell, cells)
        nodes[node_id_for(cell)] = Node(
            node_id=node_id_for(cell),
            x_m=cell[0] * CELL_PITCH_M,
            y_m=cell[1] * CELL_PITCH_M,
            kind=kind,
        )

    edges = []
    seen = set()
    for cell in sorted(special):
        for neighbour in _neighbours(cell, cells):
            if neighbour in special:
                # Directly adjacent special nodes form one single-cell edge.
                pair = frozenset((cell, neighbour))
                if pair in seen:
                    continue
                seen.add(pair)
                edges.append(
                    Edge(
                        a=node_id_for(cell),
                        b=node_id_for(neighbour),
                        travel_ticks=TICKS_PER_CELL,
                        zone_id=_zone_for_cell(cell, cells),
                        cell_count=1,
                    )
                )
                continue

            path = _walk_corridor(neighbour, cell, cells, stop_cells=stops)
            end = path[-1]
            pair = frozenset((cell, end))
            if pair in seen:
                continue
            seen.add(pair)
            edges.append(
                Edge(
                    a=node_id_for(cell),
                    b=node_id_for(end),
                    travel_ticks=len(path) * TICKS_PER_CELL,
                    zone_id=_zone_for_cell(cell, cells),
                    cell_count=len(path),
                )
            )

    adjacency = {node_id: [] for node_id in nodes}
    for edge in edges:
        adjacency[edge.a].append((edge.b, edge.travel_ticks, edge.zone_id))
        adjacency[edge.b].append((edge.a, edge.travel_ticks, edge.zone_id))
    for node_id in adjacency:
        adjacency[node_id].sort()

    arena = ArenaMap(
        map_version=MAP_VERSION,
        nodes=nodes,
        edges=tuple(edges),
        adjacency_table=adjacency,
    )
    _check_connected(arena)
    return arena


def _check_connected(arena):
    reached = arena.dijkstra(next(iter(arena.nodes)))
    if len(reached) != arena.node_count:
        raise MapError("Topometric map is not connected")


def verification_report():
    """Return the facts section 5.1 must record about both maps."""

    grid = build_grid_map()
    arena = build_topometric_map()

    degrees = {node_id: len(arena.neighbours(node_id)) for node_id in arena.nodes}
    travel_times = sorted({edge.travel_ticks for edge in arena.edges})

    return {
        "map_version": MAP_VERSION,
        "grid_nodes": grid.node_count,
        "grid_obstacles": len(grid.obstacles),
        "grid_cells_total": GRID_COLS * GRID_ROWS,
        "topometric_nodes": arena.node_count,
        "topometric_edges": arena.edge_count,
        "topometric_stations": len(arena.stations),
        "topometric_intersections": len(arena.intersections),
        "isolated_nodes": sorted(n for n, d in degrees.items() if d == 0),
        "edge_travel_ticks": travel_times,
        "one_node_per_tick": travel_times == [TICKS_PER_CELL],
        "tick_ms": TICK_MS,
        "cell_pitch_m": CELL_PITCH_M,
        "arena_width_m": round(GRID_COLS * CELL_PITCH_M, 3),
        "arena_length_m": round(GRID_ROWS * CELL_PITCH_M, 3),
        "rover_speed_m_s": ROVER_SPEED_M_S,
        "ticks_per_cell": TICKS_PER_CELL,
        "ticks_per_m": TICKS_PER_M,
        "dwell_ticks": DWELL_TICKS,
    }
