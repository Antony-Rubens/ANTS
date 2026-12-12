"""Zone file round trip and validation (section 4.4)."""

import json

import pytest

from execution.manager import DEMO_ZONES
from execution.reservations import KIND_CORRIDOR
from execution.zone_config import (
    ZoneConfigError,
    dump_zones,
    load_zones,
)


def test_the_checked_in_zone_file_loads():
    zones, meta = load_zones("config/arena_zones.json")
    assert meta["map_version"] == "ants-arena-v1"
    assert meta["status"] == "proposed"
    assert {zone.zone_id for zone in zones} == {
        "station-pickup", "crossing-main", "corridor-west",
    }
    corridor = [zone for zone in zones if zone.kind == KIND_CORRIDOR][0]
    assert corridor.direction == ("N-5-3", "N-5-9")


def test_dump_then_load_round_trip(tmp_path):
    path = tmp_path / "zones.json"
    path.write_text(
        json.dumps(dump_zones(DEMO_ZONES, status="agreed",
                              agreed_by=["Antony", "Aslin"])),
        encoding="utf-8",
    )
    zones, meta = load_zones(path)
    assert [zone.zone_id for zone in zones] == [z.zone_id for z in DEMO_ZONES]
    assert meta["status"] == "agreed"
    assert meta["agreed_by"] == ["Antony", "Aslin"]


@pytest.mark.parametrize("document,message", [
    ({}, "no zones"),
    ({"zones": []}, "no zones"),
    ({"zones": [{"zone_id": "a", "kind": "corridor", "nodes": []}]},
     "node list"),
    ({"zones": [{"zone_id": "a", "kind": "hallway", "nodes": ["N-1-0"]}]},
     "unknown kind"),
    ({"zones": [{"zone_id": "a", "kind": "station", "nodes": ["N-1-0"],
                 "direction": ["N-1-0"]}]}, "direction"),
    ({"zones": [{"kind": "station", "nodes": ["N-1-0"]}]}, "zone_id"),
])
def test_bad_zone_files_are_rejected(tmp_path, document, message):
    path = tmp_path / "zones.json"
    path.write_text(json.dumps(document), encoding="utf-8")
    with pytest.raises(ZoneConfigError, match=message):
        load_zones(path)


def test_duplicate_zone_ids_are_rejected(tmp_path):
    path = tmp_path / "zones.json"
    path.write_text(json.dumps({"zones": [
        {"zone_id": "same", "kind": "station", "nodes": ["N-1-0"]},
        {"zone_id": "same", "kind": "station", "nodes": ["N-1-2"]},
    ]}), encoding="utf-8")
    with pytest.raises(ZoneConfigError, match="duplicate"):
        load_zones(path)


def test_a_missing_file_is_rejected(tmp_path):
    with pytest.raises(ZoneConfigError, match="cannot read"):
        load_zones(tmp_path / "missing.json")
