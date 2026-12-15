"""Digital Twin dashboard API tests (section 5.5)."""

import json

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from backend.app.dashboard_api import create_app
from planning.maps import CELL_PITCH_M
from backend.app.operator_world import (
    POSE_DEGRADED,
    POSE_STALE,
    POSE_VALID,
    TASK_ASSIGNED,
    TASK_COMPLETED,
    TASK_IN_PROGRESS,
    OperatorWorld,
)


@pytest.fixture()
def world():
    return OperatorWorld()


@pytest.fixture()
def client(world):
    return TestClient(create_app(world, live_feed=False))


def test_health_and_map(client):
    assert client.get("/api/health").json()["status"] == "ok"
    arena = client.get("/api/map").json()
    assert arena["map_version"] == "ants-arena-v1"
    assert len(arena["nodes"]) == 27
    assert len(arena["edges"]) == 32


def test_state_snapshot_shape(client):
    state = client.get("/api/state").json()
    for key in (
        "map_version",
        "tick",
        "arena",
        "rovers",
        "tasks",
        "plans",
        "reservations",
        "planner",
        "events",
    ):
        assert key in state
    assert len(state["rovers"]) == 3
    assert all("localization" in rover for rover in state["rovers"])
    assert len(state["arena"]["nodes"]) == 27


def test_state_uses_the_shared_world_frame(client):
    arena = client.get("/api/state").json()["arena"]
    node = next(n for n in arena["nodes"] if n["node_id"] == "N-5-9")
    assert node["x_m"] == pytest.approx(5 * CELL_PITCH_M)
    assert node["y_m"] == pytest.approx(9 * CELL_PITCH_M)


def test_submit_task_assigns_a_rover(client):
    response = client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-9-10"},
    )
    assert response.status_code == 200
    payload = response.json()
    assert payload["task"]["pickup_node"] == "N-1-2"
    states = {task["state"] for task in payload["state"]["tasks"]}
    assert "QUEUED" in states or "ASSIGNED" in states


def test_submit_task_rejects_unknown_node(client):
    response = client.post(
        "/api/tasks",
        json={"pickup_node": "N-99-1", "dropoff_node": "N-1-2"},
    )
    assert response.status_code == 400
    assert "Unknown node" in response.json()["detail"]


def test_submit_task_rejects_same_node(client):
    response = client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-1-2"},
    )
    assert response.status_code == 400


def test_replan_endpoint_returns_planner_status(client):
    response = client.post("/api/replan")
    assert response.status_code == 200
    assert "planner" in response.json()


def test_plan_history_keeps_plan_ids(client):
    client.post("/api/replan")
    plans = client.get("/api/plans/r1").json()["plans"]
    assert plans
    for plan in plans:
        assert plan["plan_id"].startswith("plan-")
        assert plan["map_version"] == "ants-arena-v1"


def test_websocket_streams_state(client):
    with client.websocket_connect("/ws") as websocket:
        payload = websocket.receive_json()
        assert payload["map_version"] == "ants-arena-v1"
        assert payload["rovers"]


def test_unknown_robot_plan_history_is_404(client):
    assert client.get("/api/plans/r99").status_code == 404


def test_world_moves_a_rover_and_completes_a_task():
    world = OperatorWorld()
    world.rovers["r2"]["battery"] = 50.0
    before = {r: (rover["x_m"], rover["y_m"]) for r, rover in world.rovers.items()}
    plan = world._active_plan("r1")
    assert plan is not None

    for _ in range(200):
        world.step()
        if plan.get("completed"):
            break

    assert plan["completed"] is True
    task = world._task(plan["task_id"])
    assert task["state"] == TASK_COMPLETED
    assert world.rovers["r1"]["node_id"] == plan["waypoints"][-1]["node_id"]
    assert (world.rovers["r1"]["x_m"], world.rovers["r1"]["y_m"]) != before["r1"]


def test_task_completion_reassigns_without_owner_churn():
    """The completed task's rover takes the queued task; no owner changes."""

    world = OperatorWorld()
    # Fill the third rover, so no rover is idle when r1 finishes.
    world.submit_task("N-1-2", "N-9-10")
    world.replan()
    owners = {
        task["task_id"]: task["robot_id"]
        for task in world.tasks
        if task["state"] in (TASK_ASSIGNED, TASK_IN_PROGRESS)
    }
    assert set(owners.values()) == {"r1", "r2", "r3"}

    plan = world._active_plan("r1")
    for _ in range(400):
        world.step()
        if plan.get("completed"):
            break
    assert plan["completed"] is True

    free_before = {
        robot_id
        for robot_id, rover in world.rovers.items()
        if not rover["task_id"]
    }
    assert free_before

    world.submit_task("N-9-4", "N-1-6")
    new_task = world.tasks[-1]
    world.step()

    assert world._task(new_task["task_id"])["robot_id"] in free_before
    for task_id, robot_id in owners.items():
        if task_id == plan["task_id"]:
            continue
        assert world._task(task_id)["robot_id"] == robot_id


def test_pose_validity_is_never_silently_current():
    assert OperatorWorld._validity(0.1) == POSE_VALID
    assert OperatorWorld._validity(1.0) == POSE_DEGRADED
    assert OperatorWorld._validity(5.0) == POSE_STALE


def test_stale_pose_is_reported_after_a_long_gap(world):
    world.step()
    rover = world.rovers["r3"]
    rover["_pose_seen_at"] = rover["_pose_seen_at"] - 5.0
    world.step(0)
    assert rover["localization"] == POSE_STALE
    assert rover["pose_age_s"] >= 1.5


def test_reservations_expose_state_and_owner(world):
    reservations = world.reservations()
    assert reservations
    for reservation in reservations:
        assert reservation["zone_id"].startswith("zone-")
        assert reservation["robot_id"] in world.rovers
        assert reservation["state"] in {
            "REQUESTED",
            "GRANTED",
            "OCCUPIED",
            "RELEASING",
            "BLOCKED",
        }


def test_config_states_role_and_rights(client):
    config = client.get("/api/config").json()
    assert config["role"] == "operator viewer"
    assert config["controls_wheels"] is False
    assert config["accepts_tasks"] is True
    assert config["auth_required"] is False
    assert config["map_version"] == "ants-arena-v1"


def test_events_can_be_saved_as_csv(client):
    client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-9-10"},
    )
    response = client.get("/api/log.csv")
    assert response.status_code == 200
    assert response.headers["content-type"].startswith("text/csv")
    lines = response.text.strip().splitlines()
    assert lines[0] == "tick,kind,detail"
    assert any("TASK_QUEUED" in line for line in lines[1:])
    assert "attachment" in response.headers["content-disposition"]


def test_tasks_can_be_saved_as_csv(client):
    client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-9-10"},
    )
    lines = client.get("/api/tasks.csv").text.strip().splitlines()
    assert lines[0].startswith("task_id,pickup_node,dropoff_node")
    assert any("N-1-2" in line for line in lines[1:])


def test_full_state_can_be_saved_as_json(client):
    response = client.get("/api/log.json")
    payload = json.loads(response.text)
    assert payload["map_version"] == "ants-arena-v1"
    assert "rovers" in payload


def test_token_protects_writes_not_reads(world, monkeypatch):
    monkeypatch.setenv("ANTS_DASHBOARD_TOKEN", "s3cret")
    client = TestClient(create_app(world, live_feed=False))

    assert client.get("/api/state").status_code == 200
    assert client.get("/api/config").json()["auth_required"] is True
    denied = client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-9-10"},
    )
    assert denied.status_code == 401
    assert client.post("/api/replan").status_code == 401

    allowed = client.post(
        "/api/tasks",
        json={"pickup_node": "N-1-2", "dropoff_node": "N-9-10"},
        headers={"X-ANTS-Token": "s3cret"},
    )
    assert allowed.status_code == 200
    assert client.post(
        "/api/replan", headers={"X-ANTS-Token": "s3cret"}
    ).status_code == 200


def test_token_closes_the_websocket_without_it(world, monkeypatch):
    monkeypatch.setenv("ANTS_DASHBOARD_TOKEN", "s3cret")
    client = TestClient(create_app(world, live_feed=False))
    with pytest.raises(WebSocketDisconnect):
        with client.websocket_connect("/ws") as websocket:
            websocket.receive_json()

    with client.websocket_connect("/ws?token=s3cret") as websocket:
        assert websocket.receive_json()["map_version"] == "ants-arena-v1"


def test_superseded_plans_are_kept(world):
    world.submit_task("N-1-2", "N-9-10")
    world.replan()

    # Free r1 the way a completed task would, then replan it.
    world.rovers["r1"]["state"] = "IDLE"
    world.rovers["r1"]["task_id"] = ""
    world.submit_task("N-9-4", "N-1-6")
    world.replan()

    history = world.plans["r1"]
    assert len(history) >= 2
    assert sum(1 for plan in history if plan["active"]) == 1
    assert history[-1]["plan_id"] != history[0]["plan_id"]


def test_hold_stops_motion_and_resume_continues(world):
    plan = world._active_plan("r1")
    world.hold("r1")
    position = (world.rovers["r1"]["x_m"], world.rovers["r1"]["y_m"])
    world.step()
    world.step()
    assert (world.rovers["r1"]["x_m"], world.rovers["r1"]["y_m"]) == position
    assert world.rovers["r1"]["state"] == "HOLDING"
    assert world.rovers["r1"]["safety_state"] == "HOLDING"

    world.resume("r1")
    assert world.rovers["r1"]["state"] == "MOVING"
    assert plan["paused"] is False
    world.step()
    assert (world.rovers["r1"]["x_m"], world.rovers["r1"]["y_m"]) != position


def test_estop_latches_until_reset(client, world):
    response = client.post("/api/estop")
    assert response.status_code == 200
    states = {rover["state"] for rover in response.json()["state"]["rovers"]}
    assert states == {"E_STOP_LATCHED"}

    assert client.post("/api/estop/reset").status_code == 200
    assert {rover["state"] for rover in world.rovers.values()}.isdisjoint(
        {"E_STOP_LATCHED"}
    )


def test_operator_actions_reject_a_wrong_state(client):
    assert client.post("/api/rovers/r1/resume").status_code == 409
    assert client.post("/api/rovers/r1/clear-fault").status_code == 409
    assert client.post("/api/rovers/r99/hold").status_code == 404


def test_task_table_exposes_cost_and_reason(client):
    state = client.get("/api/state").json()
    assigned = [
        task for task in state["tasks"] if task["state"] in ("ASSIGNED", "IN_PROGRESS")
    ]
    assert assigned
    assert all(task["cost_ticks"] > 0 for task in assigned)
    assert all("dwell" in task["reason"] for task in assigned)
    assert all(task["trigger"] for task in assigned)
