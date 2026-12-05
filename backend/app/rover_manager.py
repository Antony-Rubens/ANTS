
"""
ANTS Rover Manager

Manages multiple rover instances in the ANTS backend.
"""

from .rover import Rover


class RoverManager:

    def __init__(self):
        # Stores rovers using robot_id as the dictionary key.
        self.rovers = {}

    def register_rover(self, robot_id):
        """Register a new rover."""

        if not isinstance(robot_id, int) or isinstance(robot_id, bool):
            raise ValueError("Robot ID must be an integer")

        if not 0 <= robot_id <= 255:
            raise ValueError("Robot ID must be between 0 and 255")

        if robot_id in self.rovers:
            raise ValueError(f"Rover {robot_id} is already registered")

        rover = Rover(robot_id)
        self.rovers[robot_id] = rover

        return rover

    def get_rover(self, robot_id):
        """Retrieve a rover using its ID."""

        if robot_id not in self.rovers:
            raise KeyError(f"Rover {robot_id} not found")

        return self.rovers[robot_id]

    def update_rover_state(self, robot_id, new_state):
        """Update the state of a registered rover."""

        rover = self.get_rover(robot_id)
        rover.update_state(new_state)

    def get_rover_status(self, robot_id):
        """Retrieve the status of one rover."""

        rover = self.get_rover(robot_id)
        return rover.get_status()

    def get_all_rover_status(self):
        """Retrieve the status of every registered rover."""

        return {
            robot_id: rover.get_status()
            for robot_id, rover in self.rovers.items()
        }

    def get_rover_count(self):
        """Return the number of registered rovers."""

        return len(self.rovers)
