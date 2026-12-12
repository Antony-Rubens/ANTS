"""Command authority tests for section 4.4."""

import pytest

from execution.authority import CommandAuthority
from protocol.packet import CMD_PACKET, ARM, ESTOP, ESTOP_RESET, Packet, VEL


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now


def packet(sequence, command=VEL, session=7, linear=200, angular=0):
    return Packet(robot_id=1, packet_type=CMD_PACKET, session_id=session,
                  sequence=sequence, velocity_mm_s=linear,
                  angular_velocity_mrad_s=angular, command=command)


def authority(clock=None):
    return CommandAuthority(1, 7, lease_ms=150, watchdog_ms=300,
                            clock=clock or FakeClock())


def test_accepted_velocity_refreshes_lease_and_watchdog():
    clock = FakeClock()
    auth = authority(clock)
    auth.arm()
    assert auth.accept(packet(1)).accepted
    clock.now = 0.14
    assert auth.lease_valid() and auth.motion_allowed()
    clock.now = 0.16
    assert not auth.lease_valid()
    assert not auth.motion_allowed()


def test_duplicate_sequence_is_rejected_and_does_not_refresh_the_lease():
    clock = FakeClock()
    auth = authority(clock)
    auth.arm()
    assert auth.accept(packet(5)).accepted
    clock.now = 0.10
    decision = auth.accept(packet(5))
    assert decision.accepted is False
    assert "duplicate" in decision.reason
    clock.now = 0.16
    assert not auth.lease_valid()


def test_stale_sequence_is_rejected():
    auth = authority()
    auth.arm()
    auth.accept(packet(9))
    assert not auth.accept(packet(8)).accepted


def test_sequence_rollover_is_accepted_as_new():
    auth = authority()
    auth.arm()
    assert auth.accept(packet(0xFFFFFFFE)).accepted
    assert auth.accept(packet(0)).accepted
    assert auth.accept(packet(1)).accepted


def test_unknown_boot_identity_is_rejected():
    auth = authority()
    auth.arm()
    decision = auth.accept(packet(1, session=8))
    assert decision.accepted is False
    assert "boot identity" in decision.reason


def test_velocity_out_of_range_is_rejected():
    auth = authority()
    auth.arm()
    decision = auth.accept(packet(1, linear=900))
    assert decision.accepted is False
    assert "out of range" in decision.reason


def test_velocity_before_arm_is_rejected():
    auth = authority()
    decision = auth.accept(packet(1))
    assert decision.accepted is False
    assert "not armed" in decision.reason


def test_estop_is_latched_and_blocks_velocity():
    auth = authority()
    auth.arm()
    assert auth.accept(packet(1)).accepted
    assert auth.accept(packet(2, command=ESTOP)).accepted
    assert auth.estop_latched
    blocked = auth.accept(packet(3))
    assert blocked.accepted is False
    assert "latched" in blocked.reason
    # ESTOP works even with a stale sequence number.
    auth2 = authority()
    auth2.arm()
    auth2.accept(packet(10))
    assert auth2.accept(packet(2, command=ESTOP)).accepted


def test_reset_unarms_and_clears_the_latch():
    auth = authority()
    auth.arm()
    auth.accept(packet(1, command=ESTOP))
    decision = auth.accept(packet(2, command=ESTOP_RESET))
    assert decision.accepted is True
    assert not auth.estop_latched
    assert not auth.armed
    assert not auth.motion_allowed()
    auth.arm()
    assert auth.accept(packet(3)).accepted is True


def test_arm_is_rejected_while_estop_is_latched():
    auth = authority()
    auth.estop_latched = True
    assert not auth.arm().accepted


def test_lease_must_be_shorter_than_watchdog():
    with pytest.raises(ValueError):
        CommandAuthority(1, 1, lease_ms=300, watchdog_ms=300)
