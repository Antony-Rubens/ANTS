
"""
ANTS Rover State Model

Represents one rover managed by the ANTS backend.
"""


class Rover:

    VALID_STATES = {
        "UNARMED",
        "IDLE",
        "MOVING",
        "WATCHDOG",
        "OBSTACLE",
        "STALL",
        "ESTOP",
    }

    def __init__(self, robot_id):
        self.robot_id = robot_id

        # Initial rover state
        self.state = "UNARMED"

        # Position in warehouse coordinates (metres)
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Velocity
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        # Battery percentage
        self.battery = 100.0

        # Fault information
        self.fault_flags = 0

    def update_position(self, x, y, theta):
        self.x = x
        self.y = y
        self.theta = theta

    def update_velocity(self, linear, angular):
        self.linear_velocity = linear
        self.angular_velocity = angular

    def update_battery(self, percentage):
        if not 0 <= percentage <= 100:
            raise ValueError("Battery must be between 0 and 100")

        self.battery = percentage

    def update_state(self, new_state):
        if new_state not in self.VALID_STATES:
            raise ValueError("Invalid rover state")

        self.state = new_state

    def get_status(self):
        return {
            "robot_id": self.robot_id,
            "state": self.state,
            "position": {
                "x": self.x,
                "y": self.y,
                "theta": self.theta,
            },
            "velocity": {
                "linear": self.linear_velocity,
                "angular": self.angular_velocity,
            },
            "battery": self.battery,
            "fault_flags": self.fault_flags,
        }
