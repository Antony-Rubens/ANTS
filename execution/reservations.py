"""Exclusive zone reservations (section 4.4).

State flow: FREE -> REQUESTED -> GRANTED -> OCCUPIED -> RELEASING -> FREE.
A zone becomes free again only after the rover footprint is clear over several
consecutive valid frames. A faulted rover keeps its zone until an operator
clears the fault.
"""

import time
from dataclasses import dataclass, field

FREE = "FREE"
REQUESTED = "REQUESTED"
GRANTED = "GRANTED"
OCCUPIED = "OCCUPIED"
RELEASING = "RELEASING"

RESERVATION_STATES = (FREE, REQUESTED, GRANTED, OCCUPIED, RELEASING)

KIND_INTERSECTION = "intersection"
KIND_CORRIDOR = "corridor"
KIND_STATION = "station"


class ReservationError(ValueError):
    """Raised when a reservation request is not allowed."""


@dataclass(frozen=True)
class Zone:
    zone_id: str
    kind: str
    nodes: tuple
    direction: tuple = ()
    hold_node: str = ""

    def __post_init__(self):
        if self.kind not in (KIND_INTERSECTION, KIND_CORRIDOR, KIND_STATION):
            raise ValueError("invalid zone kind")
        if not self.nodes:
            raise ValueError("a zone needs at least one node")
        if self.direction and len(self.direction) != 2:
            raise ValueError("a direction is a (from_node, to_node) pair")


@dataclass
class Reservation:
    zone: Zone
    state: str = FREE
    robot_id: str = ""
    reason: str = ""
    since: float = 0.0
    waiting: list = field(default_factory=list)
    clear_frames: int = 0
    faulted: bool = False


class ZoneReservations:
    """Exclusive zones for one arena; one holder per zone at a time."""

    def __init__(self, zones, release_frames=3, clock=None):
        if release_frames < 1:
            raise ValueError("release_frames must be at least 1")
        self.release_frames = release_frames
        self.clock = clock or time.monotonic
        self.zones = {}
        for zone in zones:
            if zone.zone_id in self.zones:
                raise ReservationError(f"duplicate zone {zone.zone_id}")
            self.zones[zone.zone_id] = Reservation(zone=zone)

    def _reservation(self, zone_id):
        try:
            return self.zones[zone_id]
        except KeyError:
            raise ReservationError(f"unknown zone {zone_id}") from None

    def request(self, zone_id, robot_id, direction=None, now=None):
        """Ask for one zone. Returns the zone state after the request."""

        now = self.clock() if now is None else now
        reservation = self._reservation(zone_id)
        zone = reservation.zone

        if reservation.robot_id == robot_id and reservation.state in (
                REQUESTED, GRANTED, OCCUPIED, RELEASING):
            reservation.state = (GRANTED if reservation.state in (REQUESTED,
                                                                  RELEASING)
                                 else reservation.state)
            reservation.reason = "already held by this rover"
            return reservation.state

        if zone.direction and direction is not None:
            if tuple(direction) != tuple(zone.direction):
                reservation.reason = "direction lock"
                self._remember_waiting(reservation, robot_id)
                return "BLOCKED"

        if reservation.state == FREE:
            reservation.state = GRANTED
            reservation.robot_id = robot_id
            reservation.since = now
            reservation.reason = ""
            reservation.clear_frames = 0
            reservation.faulted = False
            reservation.waiting = [r for r in reservation.waiting if r != robot_id]
            return reservation.state

        self._remember_waiting(reservation, robot_id)
        reservation.reason = f"blocked: held by {reservation.robot_id}"
        return "BLOCKED"

    def _remember_waiting(self, reservation, robot_id):
        if robot_id not in reservation.waiting:
            reservation.waiting.append(robot_id)

    def release(self, zone_id, robot_id, now=None):
        now = self.clock() if now is None else now
        reservation = self._reservation(zone_id)
        if reservation.robot_id != robot_id:
            raise ReservationError("only the holder can release a zone")
        if reservation.faulted:
            raise ReservationError("faulted rover keeps its zone until cleared")
        reservation.state = RELEASING
        reservation.clear_frames = 0
        reservation.since = now
        return reservation.state

    def observe(self, robot_id, footprint_nodes, valid=True):
        """Apply one valid pose frame: occupancy and clearance release."""

        footprint = set(footprint_nodes)
        for reservation in self.zones.values():
            zone_nodes = set(reservation.zone.nodes)
            if reservation.robot_id != robot_id:
                continue
            inside = bool(zone_nodes & footprint)

            if reservation.state == GRANTED and inside:
                reservation.state = OCCUPIED
                reservation.clear_frames = 0
                reservation.reason = ""
                continue

            if reservation.state in (OCCUPIED, RELEASING):
                if not valid:
                    # An invalid frame proves nothing, so the wait restarts.
                    reservation.clear_frames = 0
                    continue
                if inside:
                    if reservation.state == RELEASING:
                        reservation.state = OCCUPIED
                    reservation.clear_frames = 0
                    continue
                reservation.clear_frames += 1
                if (reservation.state == RELEASING
                        and reservation.clear_frames >= self.release_frames):
                    self._free(reservation)

    def _free(self, reservation):
        reservation.state = FREE
        reservation.robot_id = ""
        reservation.since = 0.0
        reservation.clear_frames = 0
        reservation.reason = ""
        reservation.faulted = False

    def fault(self, robot_id, reason="rover fault"):
        """Keep every zone of a faulted rover reserved."""

        held = 0
        for reservation in self.zones.values():
            if reservation.robot_id == robot_id:
                reservation.faulted = True
                reservation.reason = reason
                held += 1
        return held

    def clear_fault(self, robot_id):
        cleared = 0
        for reservation in self.zones.values():
            if reservation.robot_id == robot_id and reservation.faulted:
                self._free(reservation)
                cleared += 1
        return cleared

    def owner(self, zone_id):
        reservation = self._reservation(zone_id)
        if reservation.state == FREE:
            return {}
        return {
            "zone_id": zone_id,
            "robot_id": reservation.robot_id,
            "state": reservation.state,
            "faulted": reservation.faulted,
        }

    def status(self):
        return [
            {
                "zone_id": reservation.zone.zone_id,
                "kind": reservation.zone.kind,
                "nodes": list(reservation.zone.nodes),
                "direction": list(reservation.zone.direction),
                "hold_node": reservation.zone.hold_node,
                "state": reservation.state,
                "robot_id": reservation.robot_id,
                "reason": reservation.reason,
                "waiting": list(reservation.waiting),
                "faulted": reservation.faulted,
                "clear_frames": reservation.clear_frames,
            }
            for reservation in sorted(self.zones.values(),
                                      key=lambda item: item.zone.zone_id)
        ]

    def blocked(self):
        """Zones where a rover is waiting for another holder."""

        return [item for item in self.status()
                if item["state"] != FREE and item["waiting"]]
