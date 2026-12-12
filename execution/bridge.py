"""Bridge from the execution manager to the real UDP packet path (4.4).

Telemetry comes in: the bridge maps the packet robot ID to the execution
manager key, and a new boot identity forces a new session, so the rover drops
to DISARMED and needs a new pose, arm and plan.

Commands go out: the bridge arms a rover once when it starts running, sends one
VEL packet per tick while it runs, a STOP when it must hold, DISARM when it is
disarmed and a latched ESTOP when the operator latches one. It never sends a
wheel command.
"""

import time

from protocol.packet import (
    ARM, CMD_PACKET, DISARM, ESTOP, ESTOP_RESET, Packet, STOP, VEL,
)

DEFAULT_LEASE_MS = 150
MAX_COMMAND_MAGNITUDE = 32767

# States where the rover must hold still but stay powered.
HOLD_STATES = ("READY", "IDLE", "HOLDING", "FAULT")


def robot_key(robot_id):
    """Execution manager key for one protocol robot ID."""

    return f"r{int(robot_id)}"


class RoverBridge:
    def __init__(self, manager, lease_ms=DEFAULT_LEASE_MS, clock=None,
                 assume_armed=False):
        if not 0 < lease_ms <= 65535:
            raise ValueError("lease_ms must be 1..65535")
        self.manager = manager
        self.lease_ms = lease_ms
        self.clock = clock or time.monotonic
        self._sequences = {}
        self._sessions = {}
        self._armed = {}
        self._last_command = {}
        self._estop = {}
        self.sent_packets = 0
        if assume_armed:
            # A bench pre-arms its rovers. The bridge still re-arms them after
            # a disarm or an ESTOP reset, because the chassis is then unarmed.
            for key in manager.rovers:
                self._armed[int(key[1:])] = True

    def _next_sequence(self, robot_id):
        value = self._sequences.get(robot_id, 0)
        self._sequences[robot_id] = (value + 1) & 0xFFFFFFFF
        return value

    def on_telemetry(self, packet):
        """Apply boot identity from telemetry. Returns True if it is used."""

        key = robot_key(packet.robot_id)
        if key not in self.manager.rovers:
            return False
        known = self._sessions.get(packet.robot_id)
        if known is None:
            self._sessions[packet.robot_id] = packet.session_id
            self.manager.rovers[key].adopt_session(packet.session_id)
            return True
        if packet.session_id == known:
            return True
        # A packet from an older boot never moves the session backwards.
        if packet.session_id < known:
            return False
        self._sessions[packet.robot_id] = packet.session_id
        manager = self.manager
        with manager.lock:
            manager.new_session(key, packet.session_id, now=self.clock())
        # The rover boots unarmed, so it needs no DISARM from us.
        robot_id = int(key[1:])
        self._armed.pop(robot_id, None)
        self._last_command[robot_id] = DISARM
        return True

    def command_packets(self, now=None, only=None):
        """One or two packets per rover that needs a change this tick."""

        now = self.clock() if now is None else now
        packets = []
        manager = self.manager
        if only is None:
            keys = sorted(manager.rovers)
        else:
            keys = [robot_key(robot_id) for robot_id in sorted(set(only))]
        for key in keys:
            with manager.lock:
                supervisor = manager.rovers[key]
                state = supervisor.state
                command = supervisor.command(now) if state == "RUNNING" else None
                state = supervisor.state
                session_id = supervisor.session_id
            robot_id = int(key[1:])

            if state == "RUNNING":
                if command is not None and command["done"]:
                    packets.append(self._emit(robot_id, STOP, session_id))
                    continue
                linear_mm = round((command or {}).get("linear_m_s", 0.0) * 1000)
                angular_mrad = round(
                    (command or {}).get("angular_rad_s", 0.0) * 1000)
                if (not -MAX_COMMAND_MAGNITUDE <= linear_mm <= MAX_COMMAND_MAGNITUDE
                        or not -MAX_COMMAND_MAGNITUDE <= angular_mrad
                        <= MAX_COMMAND_MAGNITUDE):
                    manager.fault(key, "command out of range")
                    packets.append(self._emit(robot_id, STOP, session_id))
                    continue
                if not self._armed.get(robot_id):
                    packets.append(self._emit(robot_id, ARM, session_id))
                    self._armed[robot_id] = True
                if command is None:
                    packets.append(self._emit(robot_id, STOP, session_id))
                else:
                    packets.append(self._emit(
                        robot_id, VEL, session_id,
                        linear_mm=linear_mm, angular_mrad=angular_mrad,
                    ))
                continue

            if self._estop.get(robot_id) and state != "E_STOP_LATCHED":
                packets.append(self._emit(robot_id, ESTOP_RESET, session_id))
                self._estop[robot_id] = False
                self._armed[robot_id] = False
                continue
            if state == "E_STOP_LATCHED":
                if not self._estop.get(robot_id):
                    packets.append(self._emit(robot_id, ESTOP, session_id))
                    self._estop[robot_id] = True
                self._armed[robot_id] = False
            elif state == "DISARMED":
                if self._last_command.get(robot_id) != DISARM:
                    packets.append(self._emit(robot_id, DISARM, session_id))
                self._armed[robot_id] = False
            elif state in HOLD_STATES:
                if self._last_command.get(robot_id) not in (STOP, DISARM, ESTOP):
                    packets.append(self._emit(robot_id, STOP, session_id))
        return packets

    def _emit(self, robot_id, command, session_id, linear_mm=0,
              angular_mrad=0):
        self._last_command[robot_id] = command
        self.sent_packets += 1
        return Packet(
            robot_id=robot_id,
            packet_type=CMD_PACKET,
            session_id=int(session_id),
            sequence=self._next_sequence(robot_id),
            velocity_mm_s=linear_mm,
            angular_velocity_mrad_s=angular_mrad,
            lease_ms=self.lease_ms,
            command=command,
        )
