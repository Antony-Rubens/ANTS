"""UDP bridge for deterministic software HIL mock rovers."""

import socket
import threading
import time

from execution.authority import CommandAuthority
from protocol.network import ROVER_PORT
from protocol.packet import (
    ARM, CMD_PACKET, DISARM, ESTOP, ESTOP_RESET, Packet, STOP, TEL_PACKET,
    VEL, encode_packet, decode_packet, ProtocolError,
)
from hil.mock_rover import MockRover


class PeriodicSchedule:
    """Drift-limited monotonic schedule, independently owned per rover."""

    def __init__(self, interval, now):
        self.interval = interval
        self.next_due = now

    def due(self, now):
        if now + 1e-12 < self.next_due:
            return False
        self.next_due += self.interval
        if self.next_due <= now:
            self.next_due = now + self.interval
        return True


class HILUDPNode:
    """One logical mock rover, driven by its runner's shared UDP socket."""

    def __init__(self, robot_id, clock=None, inactivity_timeout=1.0,
                 enforce_authority=False, lease_ms=150, watchdog_ms=300,
                 max_speed_m_s=None, max_yaw_rad_s=None):
        self.rover = MockRover(robot_id, clock=clock,
                               inactivity_timeout=inactivity_timeout)
        self._sequence = 0
        self._lock = threading.RLock()
        self._clock = clock or time.monotonic
        # The mock rover stands in for the ESP32, so it can judge commands with
        # the same authority rules: boot identity, sequence, lease and ESTOP.
        self.authority = None
        self._authority_limits = {}
        if max_speed_m_s is not None:
            self._authority_limits["max_speed_m_s"] = float(max_speed_m_s)
        if max_yaw_rad_s is not None:
            self._authority_limits["max_yaw_rad_s"] = float(max_yaw_rad_s)
        if enforce_authority:
            self.authority = CommandAuthority(
                robot_id, self.rover.boot_id, lease_ms=lease_ms,
                watchdog_ms=watchdog_ms, clock=self._clock,
                now=self._clock(), **self._authority_limits,
            )

    def apply(self, packet):
        with self._lock:
            if self.authority is not None:
                decision = self.authority.accept(packet, self._clock())
                if not decision.accepted:
                    raise RuntimeError(decision.reason)
            if packet.command == ARM:
                self.rover.arm()
            elif packet.command == VEL:
                self.rover.set_velocity(packet.velocity_mm_s / 1000.0,
                                        packet.angular_velocity_mrad_s / 1000.0)
            elif packet.command == STOP:
                self.rover.stop()
            elif packet.command == DISARM:
                if self.rover.state == "ESTOP":
                    raise RuntimeError("ESTOP is latched; reset it explicitly")
                self.rover.stop()
                self.rover.state = "UNARMED"
            elif packet.command == ESTOP:
                self.rover.emergency_stop()
            elif packet.command == ESTOP_RESET:
                if self.rover.state != "ESTOP":
                    raise RuntimeError("ESTOP is not active")
                self.rover.stop()
                self.rover.state = "UNARMED"

    def pre_arm(self):
        """Bench convenience: arm the rover and its authority at start."""

        with self._lock:
            self.rover.arm()
            if self.authority is not None:
                self.authority.arm(self._clock())

    def reboot(self, boot_id=None):
        with self._lock:
            boot_id = self.rover.reboot(boot_id)
            if self.authority is not None:
                self.authority = CommandAuthority(
                    self.rover.robot_id, boot_id,
                    lease_ms=round(self.authority.lease_s * 1000),
                    watchdog_ms=round(self.authority.watchdog_s * 1000),
                    clock=self._clock, now=self._clock(),
                    **self._authority_limits,
                )
            return boot_id

    def update(self, dt):
        """Advance the rover and apply the lease as a stop-on-hold rule."""

        with self._lock:
            if (self.authority is not None
                    and self.rover.state == "MOVING"
                    and not self.authority.motion_allowed(self._clock())):
                # No accepted command inside the lease: stop without waiting
                # for the next packet.
                self.rover.linear_velocity = 0.0
                self.rover.angular_velocity = 0.0
                self.rover.state = "WATCHDOG"
                self.rover._last_command_time = None
                self.authority.disarm()
            self.rover.update(dt)

    def telemetry(self):
        with self._lock:
            rover = self.rover
            packet = Packet(
                robot_id=rover.robot_id, packet_type=TEL_PACKET,
                session_id=rover.boot_id,
                sequence=self._sequence,
                velocity_mm_s=round(rover.linear_velocity * 1000),
                angular_velocity_mrad_s=round(rover.angular_velocity * 1000),
                rover_state={"UNARMED": 0, "IDLE": 1, "MOVING": 2,
                             "WATCHDOG": 3, "ESTOP": 6}[rover.state],
            )
            self._sequence = (self._sequence + 1) & 0xFFFFFFFF
            return packet


class HILRunner:
    """Owns one shared socket and independently scheduled mock rover nodes."""

    def __init__(self, robot_ids=(1, 2, 3), host="127.0.0.1",
                 backend_address=None, telemetry_interval=0.1,
                 inactivity_timeout=1.0, clock=None,
                 enforce_authority=False, max_speed_m_s=None,
                 max_yaw_rad_s=None, rover_port=ROVER_PORT):
        self.host = host
        self.rover_port = int(rover_port)
        self.backend_address = backend_address
        self.telemetry_interval = telemetry_interval
        self.clock = clock or time.monotonic
        self.nodes = [HILUDPNode(robot_id, clock=self.clock,
                                 inactivity_timeout=inactivity_timeout,
                                 enforce_authority=enforce_authority,
                                 max_speed_m_s=max_speed_m_s,
                                 max_yaw_rad_s=max_yaw_rad_s)
                      for robot_id in robot_ids]
        self._nodes_by_id = {node.rover.robot_id: node for node in self.nodes}
        if len(self._nodes_by_id) != len(self.nodes):
            raise ValueError("robot_ids must be unique")
        self.socket = None
        self.running = False
        self.thread = None
        self.worker_error = None
        self.invalid_packets = 0

    @property
    def local_address(self):
        return self.socket.getsockname() if self.socket is not None else None

    def start(self):
        if self.running:
            return
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind((self.host, self.rover_port))
            sock.settimeout(0.02)
        except OSError:
            sock.close()
            raise
        self.socket = sock
        self.worker_error = None
        self.running = True
        self.thread = threading.Thread(target=self._run, args=(sock,), daemon=True)
        try:
            self.thread.start()
        except Exception:
            self.running = False
            self.thread = None
            self.socket = None
            sock.close()
            raise

    def _run(self, sock):
        schedules = {node.rover.robot_id: PeriodicSchedule(
            self.telemetry_interval, self.clock()) for node in self.nodes}
        previous = self.clock()
        try:
            while self.running:
                try:
                    data, _address = sock.recvfrom(1024)
                    try:
                        packet = decode_packet(data)
                        if packet.packet_type != CMD_PACKET:
                            self.invalid_packets += 1
                        else:
                            node = self._nodes_by_id.get(packet.robot_id)
                            if node is None:
                                self.invalid_packets += 1
                            else:
                                try:
                                    node.apply(packet)
                                except (ValueError, RuntimeError):
                                    self.invalid_packets += 1
                    except ProtocolError:
                        self.invalid_packets += 1
                except socket.timeout:
                    pass
                if not self.running:
                    break
                now = self.clock()
                dt = max(0.0, now - previous)
                previous = now
                for node in self.nodes:
                    node.update(dt)
                    if schedules[node.rover.robot_id].due(now):
                        self._send_telemetry(sock, node)
        except Exception as exc:
            if self.running:
                self.worker_error = exc
                self.running = False

    def reboot(self, robot_id, boot_id=None):
        """Reset one mock rover during a trial."""

        node = self._nodes_by_id.get(robot_id)
        if node is None:
            raise KeyError(f"unknown robot {robot_id}")
        return node.reboot(boot_id)

    def _send_telemetry(self, sock, node):
        if self.backend_address is None:
            return
        sock.sendto(encode_packet(node.telemetry()), self.backend_address)

    def stop(self):
        self.running = False
        sock, self.socket = self.socket, None
        if sock is not None:
            sock.close()
        thread, self.thread = self.thread, None
        if thread is not None and thread is not threading.current_thread():
            thread.join()
        if self.worker_error is not None:
            error, self.worker_error = self.worker_error, None
            raise RuntimeError("HIL worker failed") from error
