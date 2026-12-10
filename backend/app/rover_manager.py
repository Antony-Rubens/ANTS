
"""
ANTS Rover Manager

Manages multiple rover instances in the ANTS backend.
"""

import threading

from protocol.packet import ROVER_STATES, TEL_PACKET

from .rover import Rover


class RoverManager:

    def __init__(self):
        # Stores rovers using robot_id as the dictionary key.
        self.rovers = {}
        # Protect the registry, telemetry updates, and status snapshots together.
        self._lock = threading.RLock()

    def register_rover(self, robot_id):
        """Register a new rover."""

        if not isinstance(robot_id, int) or isinstance(robot_id, bool):
            raise ValueError("Robot ID must be an integer")

        if not 0 <= robot_id <= 255:
            raise ValueError("Robot ID must be between 0 and 255")

        with self._lock:
            if robot_id in self.rovers:
                raise ValueError(f"Rover {robot_id} is already registered")

            rover = Rover(robot_id)
            self.rovers[robot_id] = rover
            return rover

    def get_rover(self, robot_id):
        """Retrieve a rover using its ID."""

        with self._lock:
            if robot_id not in self.rovers:
                raise KeyError(f"Rover {robot_id} not found")
            return self.rovers[robot_id]

    def update_rover_state(self, robot_id, new_state):
        """Update the state of a registered rover."""

        with self._lock:
            rover = self.get_rover(robot_id)
            rover.update_state(new_state)

    def update_rover_telemetry(self, packet):
        """Apply decoded telemetry fields to a registered rover atomically."""
        # Validate the complete input before taking action on the Rover. Packet
        # instances normally come from decode_packet, but this method is also a
        # public boundary and can receive manually constructed objects.
        try:
            packet_type = packet.packet_type
            robot_id = packet.robot_id
            velocity_mm_s = packet.velocity_mm_s
            angular_velocity_mrad_s = packet.angular_velocity_mrad_s
            fault_flags = packet.fault_flags
            rover_state = packet.rover_state
        except AttributeError as exc:
            raise ValueError("Telemetry packet is missing a required field") from exc

        if packet_type != TEL_PACKET:
            raise ValueError("Expected a telemetry packet")

        integer_fields = {
            "robot_id": (robot_id, 0, 255),
            "velocity_mm_s": (velocity_mm_s, -32768, 32767),
            "angular_velocity_mrad_s": (angular_velocity_mrad_s, -32768, 32767),
            "fault_flags": (fault_flags, 0, 65535),
            "rover_state": (rover_state, 0, 255),
        }
        for field_name, (value, minimum, maximum) in integer_fields.items():
            if (not isinstance(value, int) or isinstance(value, bool)
                    or not minimum <= value <= maximum):
                raise ValueError(f"Invalid telemetry {field_name}")

        state = ROVER_STATES.get(rover_state)
        if state is None:
            raise ValueError("Invalid telemetry rover_state")

        # Convert all values before acquiring the lock or mutating any Rover.
        linear_velocity = velocity_mm_s / 1000.0
        angular_velocity = angular_velocity_mrad_s / 1000.0

        with self._lock:
            rover = self.get_rover(robot_id)
            rover.linear_velocity = linear_velocity
            rover.angular_velocity = angular_velocity
            rover.fault_flags = fault_flags
            rover.state = state

    def get_rover_status(self, robot_id):
        """Retrieve the status of one rover."""

        with self._lock:
            rover = self.get_rover(robot_id)
            return rover.get_status()

    def get_all_rover_status(self):
        """Retrieve the status of every registered rover."""

        with self._lock:
            return {
                robot_id: rover.get_status()
                for robot_id, rover in self.rovers.items()
            }

    def get_rover_count(self):
        """Return the number of registered rovers."""

        with self._lock:
            return len(self.rovers)
