"""Session replay buffer for the Digital Twin (section 5.5).

The plan asks for a replay view when time permits: robot tracks, task events,
planner decisions, reservation transitions and safety interventions. This
module keeps a short history of compact frames in memory. It is a record, not a
control path, so it can never affect a rover.
"""

FRAME_LIMIT = 600  # 5 minutes at two frames per second


class ReplayRecorder:
    """Ring buffer of compact world frames."""

    def __init__(self, limit=FRAME_LIMIT):
        if limit < 1:
            raise ValueError("limit must be at least one frame")
        self.limit = int(limit)
        self.frames = []

    def record(self, tick, clock_s, rovers, tasks, events, reservations):
        """Store one compact frame. Old frames fall off the front."""

        frame = {
            "tick": int(tick),
            "clock_s": float(clock_s),
            "rovers": {
                robot_id: {
                    "x_m": round(rover["x_m"], 3),
                    "y_m": round(rover["y_m"], 3),
                    "theta_rad": round(rover["theta_rad"], 3),
                    "state": rover["state"],
                    "safety_state": rover["safety_state"],
                    "localization": rover["localization"],
                    "task_id": rover["task_id"],
                }
                for robot_id, rover in rovers.items()
            },
            "tasks": {
                task["task_id"]: task["state"] for task in tasks
            },
            "events": [dict(event) for event in events],
            "reservations": [
                {
                    "zone_id": reservation["zone_id"],
                    "robot_id": reservation["robot_id"],
                    "state": reservation["state"],
                }
                for reservation in reservations
            ],
        }
        self.frames.append(frame)
        del self.frames[:-self.limit]
        return frame

    def tracks(self):
        """One ordered point list per rover: tick, x and y."""

        tracks = {}
        for frame in self.frames:
            for robot_id, rover in frame["rovers"].items():
                tracks.setdefault(robot_id, []).append(
                    {
                        "tick": frame["tick"],
                        "x_m": rover["x_m"],
                        "y_m": rover["y_m"],
                        "localization": rover["localization"],
                    }
                )
        return tracks

    def at(self, index):
        if not self.frames:
            raise IndexError("no frames recorded")
        return self.frames[int(index)]

    def clear(self):
        self.frames = []
