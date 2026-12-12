"""Bridge from the execution manager to the real UDP packet path (4.4).

Telemetry comes in: the bridge maps the packet robot ID to the execution
manager key, and a new boot identity forces a new session, so the rover drops
to DISARMED and needs a new pose, arm and plan.

Commands go out: the bridge turns one supervisor command into one VEL packet,
or a STOP packet when the rover must not move. It never sends a wheel command.
"""

import time

from protocol.packet import CMD_PACKET, Packet, STOP, VEL

DEFAULT_LEASE_MS = 150
DEFAULT_MAX_SEND_MM_S = 32767


def robot_key(robot_id):
    """Execution manager key for one protocol robot ID."""

    return f"r{int(robot_id)}"


class RoverBridge:
    def __init__(self, manager, lease_ms=DEFAULT_LEASE_MS, clock=None):
        if not 0 < lease_ms <= 65535:
            raise ValueError("lease_ms must be 1..65535")
        self.manager = manager
        self.lease_ms = lease_ms
        self.clock = clock or time.monotonic
        self._sequences = {}
        self._sessions = {}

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
        self.manager.new_session(key, packet.session_id, now=self.clock())
        return True

    def command_packets(self, now=None):
        """One packet per rover for this tick: VEL when running, else STOP."""

        now = self.clock() if now is None else now
        packets = []
        for key in sorted(self.manager.rovers):
            robot_id = int(key[1:])
            supervisor = self.manager.rovers[key]
            command = supervisor.command(now)
            if command is not None and not command["done"]:
                linear_mm = round(command["linear_m_s"] * 1000)
                angular_mrad = round(command["angular_rad_s"] * 1000)
                if not -DEFAULT_MAX_SEND_MM_S <= linear_mm <= DEFAULT_MAX_SEND_MM_S:
                    self.manager.fault(key, "linear command out of range")
                    packets.append(self._packet(robot_id, STOP,
                                                supervisor.session_id))
                    continue
                if not -DEFAULT_MAX_SEND_MM_S <= angular_mrad <= DEFAULT_MAX_SEND_MM_S:
                    self.manager.fault(key, "angular command out of range")
                    packets.append(self._packet(robot_id, STOP,
                                                supervisor.session_id))
                    continue
                packets.append(self._packet(
                    robot_id, VEL, supervisor.session_id,
                    linear_mm=linear_mm, angular_mrad=angular_mrad,
                ))
            elif supervisor.state == "RUNNING":
                # The manager asked for no motion while running: send STOP.
                packets.append(self._packet(robot_id, STOP,
                                            supervisor.session_id))
        return packets

    def _packet(self, robot_id, command, session_id, linear_mm=0,
                angular_mrad=0):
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
