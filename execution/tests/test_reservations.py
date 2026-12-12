"""Zone reservation tests for section 4.4."""

import pytest

from execution.reservations import (
    FREE,
    GRANTED,
    OCCUPIED,
    RELEASING,
    KIND_CORRIDOR,
    KIND_INTERSECTION,
    ReservationError,
    Zone,
    ZoneReservations,
)


def zones():
    return [
        Zone("crossing", KIND_INTERSECTION, ("N-5-7", "N-5-9")),
        Zone("corridor", KIND_CORRIDOR, ("N-5-3", "N-5-4"),
             direction=("N-5-3", "N-5-9")),
    ]


def manager():
    return ZoneReservations(zones(), release_frames=3)


def test_one_holder_at_a_time_and_the_other_rover_waits():
    zones_ = manager()
    assert zones_.request("crossing", "r1", now=0.0) == GRANTED
    assert zones_.request("crossing", "r2", now=0.1) == "BLOCKED"
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["robot_id"] == "r1"
    assert status["crossing"]["waiting"] == ["r2"]
    assert zones_.blocked()[0]["zone_id"] == "crossing"


def test_same_rover_request_is_idempotent():
    zones_ = manager()
    zones_.request("crossing", "r1", now=0.0)
    zones_.observe("r1", ["N-5-7"])
    assert zones_.request("crossing", "r1", now=0.1) == OCCUPIED


def test_corridor_direction_lock_blocks_the_other_way():
    zones_ = manager()
    assert zones_.request("corridor", "r1",
                          direction=("N-5-3", "N-5-9"), now=0.0) == GRANTED
    assert zones_.request("corridor", "r2",
                          direction=("N-5-9", "N-5-3"), now=0.1) == "BLOCKED"


def test_zone_becomes_occupied_then_releases_after_clear_frames():
    zones_ = manager()
    zones_.request("crossing", "r1", now=0.0)
    zones_.observe("r1", ["N-5-7"])
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == OCCUPIED

    zones_.release("crossing", "r1", now=1.0)
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == RELEASING

    zones_.observe("r1", [])
    zones_.observe("r1", [])
    assert {item["zone_id"]: item for item in zones_.status()}["crossing"][
        "state"] == RELEASING
    zones_.observe("r1", [])
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == FREE
    assert status["crossing"]["robot_id"] == ""


def test_invalid_frame_restarts_the_clearance_count():
    zones_ = manager()
    zones_.request("crossing", "r1", now=0.0)
    zones_.observe("r1", ["N-5-7"])
    zones_.release("crossing", "r1", now=1.0)

    zones_.observe("r1", [])
    zones_.observe("r1", [])
    zones_.observe("r1", [], valid=False)
    zones_.observe("r1", [])
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == RELEASING
    zones_.observe("r1", [])
    zones_.observe("r1", [])
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == FREE


def test_a_faulted_rover_keeps_its_zone_until_an_operator_clears_it():
    zones_ = manager()
    zones_.request("crossing", "r1", now=0.0)
    zones_.observe("r1", ["N-5-7"])
    zones_.fault("r1", "wheel stall")

    with pytest.raises(ReservationError):
        zones_.release("crossing", "r1")
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["faulted"] is True
    assert status["crossing"]["robot_id"] == "r1"

    zones_.clear_fault("r1")
    status = {item["zone_id"]: item for item in zones_.status()}
    assert status["crossing"]["state"] == FREE


def test_only_the_holder_can_release():
    zones_ = manager()
    zones_.request("crossing", "r1", now=0.0)
    with pytest.raises(ReservationError):
        zones_.release("crossing", "r2")


def test_unknown_zone_and_duplicate_zone_are_rejected():
    with pytest.raises(ReservationError):
        manager().request("nowhere", "r1")
    with pytest.raises(ReservationError):
        ZoneReservations([Zone("a", KIND_INTERSECTION, ("N-1",)),
                          Zone("a", KIND_INTERSECTION, ("N-2",))])


def test_zone_kind_must_be_one_of_the_three():
    with pytest.raises(ValueError):
        Zone("weird", "parking-lot", ("N-1",))
