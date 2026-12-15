"""Session replay tests (section 5.5)."""

from fastapi.testclient import TestClient

from backend.app.dashboard_api import create_app
from backend.app.operator_world import OperatorWorld
from backend.app.replay import ReplayRecorder


def _frame(tick, x):
    return {
        "r1": {
            "x_m": x,
            "y_m": 1.0,
            "theta_rad": 0.0,
            "state": "MOVING",
            "safety_state": "NOMINAL",
            "localization": "VALID",
            "task_id": "T001",
        }
    }


def test_recorder_keeps_a_bounded_history():
    recorder = ReplayRecorder(limit=3)
    for tick in range(5):
        recorder.record(tick, tick / 10.0, _frame(tick, tick), [], [], [])
    assert len(recorder.frames) == 3
    assert [frame["tick"] for frame in recorder.frames] == [2, 3, 4]


def test_tracks_follow_the_recorded_poses():
    recorder = ReplayRecorder()
    for tick in range(3):
        recorder.record(tick, tick / 10.0, _frame(tick, tick), [], [], [])
    track = recorder.tracks()["r1"]
    assert [point["x_m"] for point in track] == [0, 1, 2]
    assert [point["tick"] for point in track] == [0, 1, 2]


def test_recorder_rejects_a_bad_limit():
    try:
        ReplayRecorder(limit=0)
    except ValueError as exc:
        assert "limit" in str(exc)
    else:  # pragma: no cover
        raise AssertionError("a zero limit must be rejected")


def test_world_records_frames_and_events_as_it_steps():
    world = OperatorWorld()
    world.step()
    world.step()
    assert len(world.replay.frames) >= 2
    frames = world.replay.frames
    assert frames[-1]["tick"] > frames[0]["tick"]
    assert frames[-1]["rovers"]["r1"]["x_m"] == world.rovers["r1"]["x_m"]
    kinds = {event["kind"] for frame in frames for event in frame["events"]}
    assert kinds


def test_operator_actions_are_captured_at_once():
    world = OperatorWorld()
    world.step()
    before = len(world.replay.frames)
    world.hold("r1")
    assert len(world.replay.frames) == before + 1
    assert world.replay.frames[-1]["rovers"]["r1"]["state"] == "HOLDING"
    assert world.replay.frames[-1]["events"][-1]["kind"] == "HOLD"

    world.estop()
    assert any(
        frame["events"][-1]["kind"] == "ESTOP"
        for frame in world.replay.frames[-3:]
    )


def test_replay_endpoint_returns_frames_and_tracks():
    world = OperatorWorld()
    world.step()
    client = TestClient(create_app(world))
    payload = client.get("/api/replay").json()
    assert payload["map_version"] == "ants-arena-v1"
    assert payload["tick_ms"] == 100
    assert payload["frame_limit"] >= 1
    assert payload["frames"]
    assert payload["frames"][-1]["tick"] == world.tick
    assert set(payload["tracks"]) == {"r1", "r2", "r3"}
    point = payload["tracks"]["r1"][0]
    assert {"tick", "x_m", "y_m", "localization"} <= set(point)
