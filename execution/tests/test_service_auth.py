"""Bearer-token protection for the execution API (section 4.4)."""

from fastapi.testclient import TestClient

from execution.manager import demo_manager
from execution.service import create_app


def test_a_token_protects_every_route():
    client = TestClient(create_app(demo_manager(), token="secret-token"))

    assert client.get("/api/status").status_code == 401
    assert client.post("/api/estop", json={}).status_code == 401
    assert client.get(
        "/api/status",
        headers={"Authorization": "Bearer wrong"},
    ).status_code == 401

    allowed = {"Authorization": "Bearer secret-token"}
    assert client.get("/api/status", headers=allowed).status_code == 200
    assert client.post("/api/estop", json={}, headers=allowed).status_code == 200
    assert client.get("/api/status", headers=allowed).json()["safety"][
        "estop_latched"] is True


def test_without_a_token_the_api_stays_open():
    client = TestClient(create_app(demo_manager()))
    assert client.get("/api/status").status_code == 200
    assert client.post("/api/rovers/r1/hold", json={}).status_code == 200


def test_a_command_needs_the_right_token_before_it_changes_state():
    client = TestClient(create_app(demo_manager(), token="secret-token"))
    response = client.post("/api/rovers/r1/hold", json={"reason": "test"})
    assert response.status_code == 401
    assert client.get(
        "/api/rovers/r1",
        headers={"Authorization": "Bearer secret-token"},
    ).json()["state"] == "DISARMED"
