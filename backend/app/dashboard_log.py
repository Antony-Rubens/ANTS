"""
Saved log for the Digital Twin (input A-5.5-5).

The dashboard keeps the last events in memory. This module turns the current
world state into a file the operator can save for the report: events as CSV,
tasks as CSV, and the full state as JSON. Nothing is written to disk here; the
API sends the text and the browser saves it.
"""

import csv
import io
import json


def _rows(world):
    with world.lock:
        return [dict(event) for event in world.events]


def events_csv(world):
    """Events as CSV with a fixed header, oldest first."""

    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(["tick", "kind", "detail"])
    for event in _rows(world):
        writer.writerow([event.get("tick", 0), event.get("kind", ""), event.get("detail", "")])
    return buffer.getvalue()


def tasks_csv(world):
    """Task lifecycle as CSV, one row per task."""

    with world.lock:
        tasks = [dict(task) for task in world.tasks]

    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(
        [
            "task_id",
            "pickup_node",
            "dropoff_node",
            "priority",
            "state",
            "robot_id",
            "plan_id",
            "created_tick",
            "reason",
        ]
    )
    for task in tasks:
        writer.writerow(
            [
                task.get("task_id", ""),
                task.get("pickup_node", ""),
                task.get("dropoff_node", ""),
                task.get("priority", 0),
                task.get("state", ""),
                task.get("robot_id", ""),
                task.get("plan_id", ""),
                task.get("created_tick", 0),
                task.get("reason", ""),
            ]
        )
    return buffer.getvalue()


def snapshot_json(world):
    """Full state as JSON, the same shape the WebSocket sends."""

    return json.dumps(world.snapshot(), indent=2)
