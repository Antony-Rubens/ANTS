"""Load and save the arena zone list (section 4.4).

The zone list is a shared decision with Team B. It lives in a JSON file, so the
zone names, nodes, hold points and direction locks can be changed without code
changes. The file records who signed it off and on which map version.
"""

import json

from execution.reservations import (
    KIND_CORRIDOR,
    KIND_INTERSECTION,
    KIND_STATION,
    ReservationError,
    Zone,
)

KINDS = (KIND_STATION, KIND_INTERSECTION, KIND_CORRIDOR)


class ZoneConfigError(ValueError):
    """Raised when a zone file cannot be used."""


def _zone_from_dict(raw, index):
    if not isinstance(raw, dict):
        raise ZoneConfigError(f"zone {index} is not an object")
    try:
        zone_id = raw["zone_id"]
        kind = raw["kind"]
        nodes = raw["nodes"]
    except KeyError as exc:
        raise ZoneConfigError(f"zone {index} is missing {exc.args[0]}") from exc
    if not isinstance(zone_id, str) or not zone_id:
        raise ZoneConfigError(f"zone {index} has no zone_id")
    if kind not in KINDS:
        raise ZoneConfigError(f"zone {zone_id} has an unknown kind {kind}")
    if not isinstance(nodes, list) or not nodes:
        raise ZoneConfigError(f"zone {zone_id} needs a node list")
    direction = raw.get("direction") or ()
    if direction and (not isinstance(direction, list) or len(direction) != 2):
        raise ZoneConfigError(f"zone {zone_id} direction is not a pair")
    hold_node = raw.get("hold_node", "")
    if not isinstance(hold_node, str):
        raise ZoneConfigError(f"zone {zone_id} hold_node is not text")
    try:
        return Zone(
            zone_id=zone_id, kind=kind, nodes=tuple(nodes),
            direction=tuple(direction), hold_node=hold_node,
        )
    except ValueError as exc:
        raise ZoneConfigError(f"zone {zone_id}: {exc}") from exc


def load_zones(path):
    """Read a zone file and return (zones, document metadata)."""

    try:
        with open(path, "r", encoding="utf-8") as handle:
            document = json.load(handle)
    except OSError as exc:
        raise ZoneConfigError(f"cannot read zone file {path}") from exc
    except ValueError as exc:
        raise ZoneConfigError(f"zone file {path} is not JSON") from exc
    if not isinstance(document, dict):
        raise ZoneConfigError("zone file must be an object")
    raw_zones = document.get("zones")
    if not isinstance(raw_zones, list) or not raw_zones:
        raise ZoneConfigError("zone file has no zones")
    zones = [_zone_from_dict(raw, index)
             for index, raw in enumerate(raw_zones)]
    ids = [zone.zone_id for zone in zones]
    if len(ids) != len(set(ids)):
        raise ZoneConfigError("zone file has duplicate zone ids")
    return tuple(zones), {
        "map_version": document.get("map_version", ""),
        "status": document.get("status", "proposed"),
        "agreed_by": list(document.get("agreed_by", [])),
        "notes": document.get("notes", ""),
    }


def dump_zones(zones, map_version="ants-arena-v1", status="proposed",
               agreed_by=(), notes=""):
    """Build the document shape that `load_zones` reads."""

    return {
        "map_version": map_version,
        "status": status,
        "agreed_by": list(agreed_by),
        "notes": notes,
        "zones": [
            {
                "zone_id": zone.zone_id,
                "kind": zone.kind,
                "nodes": list(zone.nodes),
                "direction": list(zone.direction),
                "hold_node": zone.hold_node,
            }
            for zone in zones
        ],
    }
