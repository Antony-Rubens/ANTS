
"""
ANTS HIL Mock Rover

Software simulation of one differential-drive rover.
This version simulates movement locally without UDP or hardware.
"""

import math


class MockRover:

    def __init__(self, robot_id, wheel_base=0.20, clock=None,
                 inactivity_timeout=1.0, boot_id=1):
        import time

        self.robot_id = robot_id
        # A reboot gives a new boot identity. The rover never resumes motion
        # after a reboot; it boots UNARMED and needs a new arm and plan.
        self.boot_id = int(boot_id)
        self.wheel_base = wheel_base
        self._clock = clock or time.monotonic
        self.inactivity_timeout = inactivity_timeout
        self._last_command_time = None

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
        self._last_command_time = self._clock()

    def set_velocity(self, linear, angular):
        if self.state not in {"IDLE", "MOVING"}:
            raise RuntimeError("Rover must be armed before movement")

        if not all(math.isfinite(v) for v in (linear, angular)):
            raise ValueError("Velocity values must be finite")

        self.linear_velocity = linear
        self.angular_velocity = angular
        self._last_command_time = self._clock()

        if linear == 0 and angular == 0:
            self.state = "IDLE"
        else:
            self.state = "MOVING"

    def stop(self):
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self._last_command_time = None

        if self.state != "ESTOP":
            self.state = "IDLE"

    def emergency_stop(self):
        self.stop()
        self.state = "ESTOP"
        self._last_command_time = None

    def update(self, dt):
        """Advance the simulated rover by dt seconds."""

        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and non-negative")

        if (self.state in {"IDLE", "MOVING"}
                and self._last_command_time is not None
                and self._clock() - self._last_command_time
                >= self.inactivity_timeout):
            self.linear_velocity = 0.0
            self.angular_velocity = 0.0
            self.state = "WATCHDOG"
            self._last_command_time = None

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

    def reboot(self, boot_id=None):
        """Simulate a reset: new boot identity, no motion, UNARMED."""

        self.boot_id = (self.boot_id + 1) if boot_id is None else int(boot_id)
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        self.state = "UNARMED"
        self._last_command_time = None
        return self.boot_id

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
