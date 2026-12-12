"""Recorded pose replay for HIL (section 4.4).

A replay file is JSON Lines, one pose per line:
{"t_s": 0.0, "robot_id": "r1", "x_m": 1.0, "y_m": 1.0, "theta_rad": 0.0}
The loader is strict so a bad capture fails before a trial starts. The replay
is deterministic: the same times give the same poses.
"""

import json
import math
import time


class ReplayError(ValueError):
    """Raised when a replay file or record is not usable."""


def _number(record, key):
    value = record.get(key)
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ReplayError(f"{key} must be a number")
    if not math.isfinite(value):
        raise ReplayError(f"{key} must be finite")
    return float(value)


class PoseReplay:
    def __init__(self, records, clock=None):
        if not records:
            raise ReplayError("replay needs at least one record")
        cleaned = []
        for record in records:
            if not isinstance(record, dict):
                raise ReplayError("each record must be an object")
            robot_id = record.get("robot_id")
            if not isinstance(robot_id, str) or not robot_id:
                raise ReplayError("robot_id must be a non-empty string")
            t_s = _number(record, "t_s")
            if t_s < 0:
                raise ReplayError("t_s cannot be negative")
            validity = record.get("validity", "VALID")
            if validity not in ("VALID", "DEGRADED", "STALE", "INVALID"):
                raise ReplayError(f"bad validity {validity}")
            cleaned.append({
                "t_s": t_s,
                "robot_id": robot_id,
                "x_m": _number(record, "x_m"),
                "y_m": _number(record, "y_m"),
                "theta_rad": _number(record, "theta_rad"),
                "validity": validity,
            })
        cleaned.sort(key=lambda item: item["t_s"])
        self.records = cleaned
        self.clock = clock or time.monotonic
        self.started_at = None

    @classmethod
    def from_jsonl(cls, path, clock=None):
        records = []
        with open(path, "r", encoding="utf-8") as handle:
            for line_number, line in enumerate(handle, start=1):
                line = line.strip()
                if not line:
                    continue
                try:
                    records.append(json.loads(line))
                except json.JSONDecodeError as exc:
                    raise ReplayError(
                        f"line {line_number} is not JSON: {exc}"
                    ) from exc
        return cls(records, clock=clock)

    @property
    def duration_s(self):
        return self.records[-1]["t_s"]

    def at(self, elapsed_s):
        """Latest pose for each robot at or before the elapsed time."""

        if elapsed_s < 0:
            raise ReplayError("elapsed time cannot be negative")
        latest = {}
        for record in self.records:
            if record["t_s"] > elapsed_s:
                break
            latest[record["robot_id"]] = record
        return [latest[robot_id] for robot_id in sorted(latest)]

    def start(self):
        self.started_at = self.clock()

    def feed(self, manager, step_s=0.1, speed=1.0):
        """Push every record into an ExecutionManager in time order."""

        if step_s <= 0:
            raise ReplayError("step_s must be greater than zero")
        if speed <= 0:
            raise ReplayError("speed must be greater than zero")

        from perception.poses import PoseMessage

        sequences = {}
        count = 0
        for record in self.records:
            robot_id = record["robot_id"]
            sequences[robot_id] = sequences.get(robot_id, 0) + 1
            pose = PoseMessage(
                robot_id=robot_id,
                x_m=record["x_m"],
                y_m=record["y_m"],
                theta_rad=record["theta_rad"],
                t_host_acq=record["t_s"] / speed,
                frame_seq=sequences[robot_id],
                validity=record["validity"],
            )
            manager.update_pose(pose, now=record["t_s"] / speed)
            count += 1
        return count
