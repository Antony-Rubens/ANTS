
"""
ANTS HIL Mock Rover

Software simulation of one differential-drive rover.
This version simulates movement locally without UDP or hardware.
"""

import math


class MockRover:

    def __init__(self, robot_id, wheel_base=0.20):
        self.robot_id = robot_id
        self.wheel_base = wheel_base

        # Position in metres and radians
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Velocity in m/s and rad/s
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.state = "UNARMED"
        self.battery = 100.0

    def arm(self):
        if self.state == "ESTOP":
            raise RuntimeError("Cannot arm while ESTOP is active")

        self.state = "IDLE"

    def set_velocity(self, linear, angular):
        if self.state not in {"IDLE", "MOVING"}:
            raise RuntimeError("Rover must be armed before movement")

        if not all(math.isfinite(v) for v in (linear, angular)):
            raise ValueError("Velocity values must be finite")

        self.linear_velocity = linear
        self.angular_velocity = angular

        if linear == 0 and angular == 0:
            self.state = "IDLE"
        else:
            self.state = "MOVING"

    def stop(self):
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        if self.state != "ESTOP":
            self.state = "IDLE"

    def emergency_stop(self):
        self.stop()
        self.state = "ESTOP"

    def update(self, dt):
        """Advance the simulated rover by dt seconds."""

        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and non-negative")

        if self.state != "MOVING":
            return

        self.x += (
            self.linear_velocity * math.cos(self.theta) * dt
        )

        self.y += (
            self.linear_velocity * math.sin(self.theta) * dt
        )

        self.theta += self.angular_velocity * dt

        # Keep orientation within -pi to pi.
        self.theta = (
            (self.theta + math.pi) % (2 * math.pi)
        ) - math.pi

    def get_telemetry(self):
        return {
            "robot_id": self.robot_id,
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
            "state": self.state,
        }
