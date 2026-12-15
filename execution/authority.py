"""Command authority: boot identity, sequence freshness and the command lease.

Section 4.4 rules:
- A packet from an unknown boot/session identity must not grant motion.
- A duplicate or stale sequence must not refresh authority.
- Rejected packets never refresh the lease or the watchdog.
- ESTOP is latched until an explicit reset.
"""

import math
import time
from dataclasses import dataclass

from protocol.packet import (
    ARM,
    CMD_PACKET,
    DISARM,
    ESTOP,
    ESTOP_RESET,
    HEARTBEAT,
    STOP,
    VEL,
)

DEFAULT_LEASE_MS = 150
DEFAULT_WATCHDOG_MS = 300
DEFAULT_MAX_SPEED_M_S = 0.25  # Zeroth review: speed limit about 0.25 m/s
DEFAULT_MAX_YAW_RAD_S = 1.5

# A sequence delta this large counts as an old packet, not a wrapped one.
SEQUENCE_HALF_RANGE = 1 << 31

MOTION_COMMANDS = (VEL, ARM, ESTOP_RESET)


@dataclass(frozen=True)
class Decision:
    accepted: bool
    reason: str = ""

    def as_dict(self):
        return {"accepted": self.accepted, "reason": self.reason}


def _accept(reason=""):
    return Decision(True, reason)


def _reject(reason):
    return Decision(False, reason)


class CommandAuthority:
    """Authority for one rover, measured on the host monotonic clock."""

    def __init__(self, robot_id, session_id, lease_ms=DEFAULT_LEASE_MS,
                 watchdog_ms=DEFAULT_WATCHDOG_MS,
                 max_speed_m_s=DEFAULT_MAX_SPEED_M_S,
                 max_yaw_rad_s=DEFAULT_MAX_YAW_RAD_S, clock=None,
                 now=0.0):
        if not 0 < lease_ms < watchdog_ms:
            raise ValueError("need 0 < lease_ms < watchdog_ms")
        if max_speed_m_s <= 0 or max_yaw_rad_s <= 0:
            raise ValueError("speed limits must be greater than zero")

        self.robot_id = robot_id
        self.session_id = int(session_id)
        self.lease_s = lease_ms / 1000.0
        self.watchdog_s = watchdog_ms / 1000.0
        self.max_speed_m_s = float(max_speed_m_s)
        self.max_yaw_rad_s = float(max_yaw_rad_s)
        self.clock = clock or time.monotonic

        start = now if now else self.clock()
        self._last_sequence = None
        self._lease_expiry = start
        self._watchdog_expiry = start + self.watchdog_s
        self.armed = False
        self.estop_latched = False
        self.last_reason = ""

    # -- timers -----------------------------------------------------------
    def lease_valid(self, now=None):
        now = self.clock() if now is None else now
        return now < self._lease_expiry

    def watchdog_valid(self, now=None):
        now = self.clock() if now is None else now
        return now < self._watchdog_expiry

    def motion_allowed(self, now=None):
        return (self.armed and not self.estop_latched
                and self.lease_valid(now) and self.watchdog_valid(now))

    def _refresh(self, now, lease_s=None):
        self._lease_expiry = now + (self.lease_s if lease_s is None else lease_s)
        self._watchdog_expiry = now + self.watchdog_s

    # -- identity and sequence -------------------------------------------
    def _sequence_is_newer(self, sequence):
        if self._last_sequence is None:
            return True
        delta = (sequence - self._last_sequence) & 0xFFFFFFFF
        return 0 < delta < SEQUENCE_HALF_RANGE

    def arm(self, now=None):
        now = self.clock() if now is None else now
        if self.estop_latched:
            return _reject("estop is latched; reset it first")
        self.armed = True
        self._refresh(now)

    def disarm(self):
        self.armed = False
        self._lease_expiry = 0.0

    def reset_estop(self, now=None):
        now = self.clock() if now is None else now
        if not self.estop_latched:
            return _reject("estop is not latched")
        self.estop_latched = False
        self.armed = False
        self._lease_expiry = 0.0
        self._watchdog_expiry = now + self.watchdog_s
        return _accept("estop reset; rover is unarmed")

    def accept(self, packet, now=None):
        """Judge one command packet. Only an accepted packet refreshes timers."""

        now = self.clock() if now is None else now
        if packet.packet_type != CMD_PACKET:
            self.last_reason = "not a command packet"
            return _reject(self.last_reason)
        if packet.robot_id != self.robot_id:
            self.last_reason = "packet for another robot"
            return _reject(self.last_reason)
        if packet.session_id != self.session_id:
            self.last_reason = "unknown boot identity"
            return _reject(self.last_reason)

        # ESTOP must always work, even with a stale sequence.
        if packet.command == ESTOP:
            self.estop_latched = True
            self.armed = False
            self._lease_expiry = 0.0
            self._watchdog_expiry = 0.0
            self._last_sequence = packet.sequence
            self.last_reason = "estop latched"
            return _accept("estop latched")

        if packet.command == ESTOP_RESET:
            decision = self.reset_estop(now)
            if decision.accepted:
                self._last_sequence = packet.sequence
            self.last_reason = decision.reason
            return decision

        if self.estop_latched:
            self.last_reason = "estop is latched"
            return _reject(self.last_reason)

        if not self._sequence_is_newer(packet.sequence):
            self.last_reason = (
                "duplicate or stale sequence "
                f"{packet.sequence} after {self._last_sequence}"
            )
            return _reject(self.last_reason)

        if packet.command == VEL:
            linear = packet.velocity_mm_s / 1000.0
            angular = packet.angular_velocity_mrad_s / 1000.0
            if not (math.isfinite(linear) and math.isfinite(angular)):
                self.last_reason = "velocity is not finite"
                return _reject(self.last_reason)
            if (abs(linear) > self.max_speed_m_s
                    or abs(angular) > self.max_yaw_rad_s):
                self.last_reason = "velocity out of range"
                return _reject(self.last_reason)
            if not self.armed:
                self.last_reason = "rover is not armed"
                return _reject(self.last_reason)
        elif packet.command == ARM:
            self.armed = True
        elif packet.command == DISARM:
            self.armed = False
            self._lease_expiry = 0.0
        elif packet.command in (STOP, HEARTBEAT):
            pass
        else:
            self.last_reason = "unknown command"
            return _reject(self.last_reason)

        self._last_sequence = packet.sequence
        self._refresh(now)
        self.last_reason = ""
        return _accept()

    def status(self, now=None):
        now = self.clock() if now is None else now
        return {
            "robot_id": self.robot_id,
            "session_id": self.session_id,
            "armed": self.armed,
            "estop_latched": self.estop_latched,
            "lease_valid": self.lease_valid(now),
            "watchdog_valid": self.watchdog_valid(now),
            "motion_allowed": self.motion_allowed(now),
            "last_sequence": self._last_sequence,
            "last_reason": self.last_reason,
        }
