"""Execution manager, API and CLI tests for section 4.4."""

import json

import pytest
from fastapi.testclient import TestClient

from execution.manager import ExecutionManager, demo_manager
from execution.service import create_app, main
from perception.poses import VALID, PoseMessage


def pose(robot_id="r1", x=1.0, y=1.0, theta=0.0, validity=VALID):
    return PoseMessage(robot_id=robot_id, x_m=x, y_m=y, theta_rad=theta,
                       t_host_acq=0.0, frame_seq=1, validity=validity)


def plan(robot_id="r1"):
    return {
        "plan_id": "plan-abc",
        "map_version": "ants-arena-v1",
        "robot_id": robot_id,
        "task_id": "T1",
        "status": "SUCCESS",
        "waypoints": [
            {"x_m": 1.2, "y_m": 1.0, "node_id": "N-1-2", "planned_tick": 0},
            {"x_m": 2.0, "y_m": 1.0, "node_id": "N-5-2", "planned_tick": 40},
        ],
        "metadata": {},
    }


def test_three_rovers_are_managed_by_default():
    manager = demo_manager()
    status = manager.status()
    assert [rover["robot_id"] for rover in status["rovers"]] == ["r1", "r2", "r3"]
    assert status["map_version"] == "ants-arena-v1"
    assert status["zones"]
    assert status["safety"] == {"estop_latched": False, "faulted": []}


def test_manager_joins_a_plan_and_a_pose_into_a_command():
    manager = ExecutionManager(robot_ids=("r1",))
    manager.update_pose(pose(), now=0.0)
    assert manager.assign_plan(plan(), now=0.0) == "plan-abc"
    manager.arm("r1", now=0.0)
    command = manager.commands(now=0.0)["r1"]
    assert command["linear_m_s"] > 0


def test_estop_stops_every_rover_and_keeps_zones_reserved():
    manager = ExecutionManager(robot_ids=("r1", "r2"))
    assert manager.request_zone("crossing-main", "r1") == "GRANTED"
    manager.estop()
    status = manager.status()
    assert status["safety"]["estop_latched"] is True
    assert all(rover["state"] == "E_STOP_LATCHED"
               for rover in status["rovers"])
    assert manager.commands() == {"r1": None, "r2": None}
    zone = {item["zone_id"]: item for item in status["zones"]}["crossing-main"]
    assert zone["faulted"] is True


def test_api_reports_status_and_404_for_a_unknown_rover():
    client = TestClient(create_app(demo_manager()))
    response = client.get("/api/status")
    assert response.status_code == 200
    assert len(response.json()["rovers"]) == 3
    assert client.get("/api/rovers/r9").status_code == 404


def test_api_control_endpoints_change_state_and_refuse_bad_transitions():
    client = TestClient(create_app(demo_manager()))

    assert client.post("/api/estop").status_code == 200
    assert client.get("/api/status").json()["safety"]["estop_latched"] is True

    assert client.post("/api/estop/reset").status_code == 200
    assert client.get("/api/status").json()["safety"]["estop_latched"] is False

    assert client.post("/api/rovers/r1/resume").status_code == 409
    assert client.post("/api/rovers/r1/clear-fault").status_code == 409
    assert client.post("/api/estop/reset").status_code == 409


def test_api_shows_zones_and_waits():
    manager = demo_manager()
    manager.request_zone("station-pickup", "r1")
    manager.wait_for("r2", "r1")
    client = TestClient(create_app(manager))
    zones = client.get("/api/zones").json()["zones"]
    assert any(zone["state"] == "GRANTED" for zone in zones)
    waits = client.get("/api/waits").json()
    assert waits["waits"][0]["waiter"] == "r2"


def test_cli_prints_one_status_snapshot(capsys):
    assert main(["--status"]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["map_version"] == "ants-arena-v1"
    assert len(payload["rovers"]) == 3


def test_unknown_robot_in_the_manager_raises_key_error():
    manager = ExecutionManager(robot_ids=("r1",))
    with pytest.raises(KeyError):
        manager.hold("r9")
