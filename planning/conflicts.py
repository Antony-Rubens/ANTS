"""
Conflict detection for planned routes.

Four conflict kinds are counted, with these exact meanings:

- VERTEX: two rovers occupy the same node at the same tick (same waypoint
  tick). Counted once per node/tick pair.
- EDGE: two rovers traverse the same edge in opposite directions with
  overlapping tick intervals (a head-on swap).
- CORRIDOR: two rovers use the same exclusive zone with overlapping tick
  intervals, including following another rover on the same edge.
- PARKED: a stationary rover sits on a node that another route uses.

Only VERTEX and EDGE conflicts are branched on by CBS. CORRIDOR conflicts are
reported for the execution manager's zone reservations, and PARKED conflicts
are handled by planning around the stationary rover.
"""

from dataclasses import dataclass

VERTEX = "VERTEX"
EDGE = "EDGE"
CORRIDOR = "CORRIDOR"
PARKED = "PARKED"

CONFLICT_KINDS = (VERTEX, EDGE, CORRIDOR, PARKED)
CBS_CONFLICT_KINDS = (VERTEX, EDGE)


@dataclass(frozen=True)
class Conflict:
    kind: str
    robot_a: str
    robot_b: str
    node_ids: tuple
    tick: int
    zone_id: str = ""
    # For EDGE conflicts: ((a, b, start, end), (b, a, start, end)) so CBS can
    # block the whole traversal interval of both rovers.
    segments: tuple = ()

    @property
    def robots(self):
        return (self.robot_a, self.robot_b)

    def as_dict(self):
        return {
            "kind": self.kind,
            "robot_a": self.robot_a,
            "robot_b": self.robot_b,
            "node_ids": list(self.node_ids),
            "tick": self.tick,
            "zone_id": self.zone_id,
        }


def path_segments(arena, path):
    """Return (from_node, to_node, start_tick, end_tick, zone_id) per leg."""

    segments = []
    for (a, ta), (b, tb) in zip(path, path[1:]):
        if a == b:
            # Wait action: no edge is traversed, so no edge or zone claim.
            continue
        segments.append((a, b, ta, tb, arena.zone_of(a, b)))
    return segments


def _overlap(start_a, end_a, start_b, end_b):
    """True when two tick intervals share at least one tick."""

    return start_a < end_b and start_b < end_a


def detect_conflicts(arena, paths, parked=None):
    """Return every conflict between the given robot paths.

    ``paths`` maps robot_id to a tuple of (node_id, tick) waypoints.
    ``parked`` maps robot_id to the node a stationary rover blocks.
    """

    conflicts = []

    robots = sorted(paths)
    for index, robot_a in enumerate(robots):
        for robot_b in robots[index + 1:]:
            conflicts.extend(_pair_conflicts(arena, robot_a, paths[robot_a], robot_b, paths[robot_b]))

    for parked_robot, node_id in sorted((parked or {}).items()):
        for robot, path in sorted(paths.items()):
            for own_node, tick in path:
                if own_node == node_id:
                    conflicts.append(
                        Conflict(PARKED, robot, parked_robot, (node_id,), tick)
                    )
                    break

    conflicts.sort(key=lambda c: (c.tick, c.kind, c.robot_a, c.robot_b))
    return conflicts


def _pair_conflicts(arena, robot_a, path_a, robot_b, path_b):
    conflicts = []

    # A waypoint is (node_id, tick); the same node at the same tick is a
    # vertex conflict. Waiting produces one waypoint per tick, so a held node
    # is counted for every tick it is held.
    for node_id, tick in sorted(set(path_a) & set(path_b)):
        conflicts.append(Conflict(VERTEX, robot_a, robot_b, (node_id,), tick))

    segments_a = path_segments(arena, path_a)
    segments_b = path_segments(arena, path_b)

    for from_a, to_a, start_a, end_a, zone_a in segments_a:
        for from_b, to_b, start_b, end_b, zone_b in segments_b:
            if not _overlap(start_a, end_a, start_b, end_b):
                continue

            if from_a == to_b and to_a == from_b:
                conflicts.append(
                    Conflict(
                        EDGE,
                        robot_a,
                        robot_b,
                        (from_a, to_a),
                        max(start_a, start_b),
                        zone_a,
                        (
                            (from_a, to_a, start_a, end_a),
                            (from_b, to_b, start_b, end_b),
                        ),
                    )
                )
                continue

            if zone_a != zone_b:
                continue
            if {from_a, to_a} == {from_b, to_b} and (from_a, to_a) == (from_b, to_b):
                # Same edge, same direction: the rear rover conflicts with the
                # lead rover's zone. A slower lead rover creates this case.
                conflicts.append(
                    Conflict(
                        CORRIDOR,
                        robot_a,
                        robot_b,
                        (from_a, to_a),
                        max(start_a, start_b),
                        zone_a,
                    )
                )
            elif from_a != from_b or to_a != to_b:
                conflicts.append(
                    Conflict(
                        CORRIDOR,
                        robot_a,
                        robot_b,
                        (from_a, to_a),
                        max(start_a, start_b),
                        zone_a,
                    )
                )

    return conflicts


def first_cbs_conflict(conflicts):
    """First conflict CBS branches on, or None."""

    for conflict in conflicts:
        if conflict.kind in CBS_CONFLICT_KINDS:
            return conflict
    return None


def count_by_kind(conflicts):
    counts = {kind: 0 for kind in CONFLICT_KINDS}
    for conflict in conflicts:
        counts[conflict.kind] = counts.get(conflict.kind, 0) + 1
    return counts
