"""Timestamped, quality-qualified rover poses (section 4.3, software only).

The pose message carries the fields the other teams agreed: robot_id, x_m,
y_m, theta_rad, the host acquisition time, the frame sequence, a validity word
and an optional confidence. Missing or implausible data never shows an old
position as current.
"""

import math
from dataclasses import dataclass

from perception.frames import jump_limit_m

VALID = "VALID"
DEGRADED = "DEGRADED"
STALE = "STALE"
INVALID = "INVALID"

VALIDITY_WORDS = (VALID, DEGRADED, STALE, INVALID)


@dataclass(frozen=True)
class PoseMessage:
    robot_id: int
    x_m: float
    y_m: float
    theta_rad: float
    t_host_acq: float
    frame_seq: int
    validity: str
    confidence: float = 1.0
    reason: str = ""

    def as_dict(self):
        return {
            "robot_id": self.robot_id,
            "x_m": round(self.x_m, 4),
            "y_m": round(self.y_m, 4),
            "theta_rad": round(self.theta_rad, 4),
            "t_host_acq": round(self.t_host_acq, 6),
            "frame_seq": self.frame_seq,
            "validity": self.validity,
            "confidence": round(self.confidence, 3),
            "reason": self.reason,
        }


@dataclass(frozen=True)
class QualityThresholds:
    """Age limits with hysteresis, set after latency is measured."""

    degraded_age_s: float = 0.20
    stale_age_s: float = 0.60
    hysteresis_s: float = 0.05

    def __post_init__(self):
        if not 0 < self.degraded_age_s < self.stale_age_s:
            raise ValueError("need 0 < degraded_age_s < stale_age_s")
        if not 0 <= self.hysteresis_s < self.degraded_age_s:
            raise ValueError("hysteresis must be smaller than the degraded age")


class PoseTracker:
    """Keep the last good pose for each robot and judge its quality."""

    def __init__(self, thresholds=None, max_jump_m=None):
        self.thresholds = thresholds or QualityThresholds()
        self.max_jump_m = (max_jump_m if max_jump_m is not None
                           else jump_limit_m())
        self._last = {}
        self._sequence = {}

    def _next_sequence(self, robot_id):
        value = self._sequence.get(robot_id, 0) + 1
        self._sequence[robot_id] = value
        return value

    def _classify(self, age_s, previous):
        thresholds = self.thresholds
        if age_s >= thresholds.stale_age_s:
            return STALE
        if age_s >= thresholds.degraded_age_s:
            return DEGRADED
        # Hysteresis: a pose that was DEGRADED stays DEGRADED until the age is
        # clearly below the limit, so the display does not flicker.
        if previous == DEGRADED and age_s > (
                thresholds.degraded_age_s - thresholds.hysteresis_s):
            return DEGRADED
        return VALID

    def observe(self, robot_id, x_m, y_m, theta_rad, now,
                confidence=1.0, frame_seq=None):
        """Accept one measured pose and return the pose message to publish."""

        for name, value in (("x_m", x_m), ("y_m", y_m), ("theta_rad", theta_rad),
                            ("now", now)):
            if not isinstance(value, (int, float)) or isinstance(value, bool):
                raise ValueError(f"{name} must be a number")
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
        if not 0.0 <= confidence <= 1.0:
            raise ValueError("confidence must be between 0 and 1")

        previous = self._last.get(robot_id)
        reason = ""
        jump = False
        if previous is not None:
            distance = math.hypot(x_m - previous.x_m, y_m - previous.y_m)
            jump = distance > self.max_jump_m

        message = PoseMessage(
            robot_id=robot_id,
            x_m=float(x_m),
            y_m=float(y_m),
            theta_rad=float(theta_rad),
            t_host_acq=float(now),
            frame_seq=(self._next_sequence(robot_id)
                       if frame_seq is None else int(frame_seq)),
            validity=INVALID if jump else VALID,
            confidence=float(confidence),
            reason=(f"jump of {math.hypot(x_m - previous.x_m, y_m - previous.y_m):.3f} m"
                    if jump else ""),
        )
        self._last[robot_id] = message
        return message

    def missing(self, robot_id, now):
        """Age the stored pose after a frame without this robot's marker."""

        previous = self._last.get(robot_id)
        if previous is None:
            return PoseMessage(
                robot_id=robot_id, x_m=0.0, y_m=0.0, theta_rad=0.0,
                t_host_acq=float(now), frame_seq=self._next_sequence(robot_id),
                validity=INVALID, confidence=0.0,
                reason="no marker seen for this robot",
            )
        age = max(0.0, now - previous.t_host_acq)
        validity = self._classify(age, previous.validity)
        message = PoseMessage(
            robot_id=robot_id,
            x_m=previous.x_m,
            y_m=previous.y_m,
            theta_rad=previous.theta_rad,
            t_host_acq=previous.t_host_acq,
            frame_seq=previous.frame_seq,
            validity=validity,
            confidence=0.0,
            reason="marker not detected",
        )
        self._last[robot_id] = message
        return message

    def current(self, robot_id):
        return self._last.get(robot_id)

    def age_s(self, robot_id, now):
        pose = self._last.get(robot_id)
        if pose is None:
            return math.inf
        return max(0.0, now - pose.t_host_acq)
