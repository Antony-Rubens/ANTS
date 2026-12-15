"""Camera pose source tests on synthetic frames (section 4.3/4.4 join)."""

import numpy as np
import pytest

from execution.manager import ExecutionManager
from perception import aruco
from perception.benchmark import synthetic_sequence
from perception.camera_source import (
    CameraPoseSource,
    PoseSourceError,
    load_calibration,
)
from perception.poses import STALE, VALID

pytestmark = pytest.mark.skipif(
    not aruco.detector_available(),
    reason="OpenCV is not installed",
)


def test_publish_sets_a_valid_pose_from_one_frame():
    matrix, frames, _truth = synthetic_sequence(1, (7,))
    manager = ExecutionManager(robot_ids=("r1",))
    source = CameraPoseSource(manager, matrix, {7: 1})

    report = source.publish(frames[0], 0.0)

    assert report["detections"] == 1
    assert report["missing"] == []
    pose = manager.rovers["r1"].pose
    assert pose.validity == VALID
    assert pose.robot_id == "r1"
    assert 3.0 < pose.x_m < 3.5


def test_a_frame_without_the_marker_marks_the_pose_invalid():
    matrix, frames, _truth = synthetic_sequence(1, (7,))
    manager = ExecutionManager(robot_ids=("r1",))
    source = CameraPoseSource(manager, matrix, {7: 1})
    source.publish(frames[0], 0.0)

    blank = np.full((800, 1200), 255, dtype=np.uint8)
    report = source.publish(blank, 2.0)

    assert report["detections"] == 0
    assert report["missing"] == ["r1"]
    # The last pose ages out; a missing marker never looks current.
    assert manager.rovers["r1"].pose.validity == STALE


def test_unknown_markers_are_reported_and_not_published():
    matrix, frames, _truth = synthetic_sequence(1, (7,))
    manager = ExecutionManager(robot_ids=("r1",))
    source = CameraPoseSource(manager, matrix, {8: 1})

    report = source.publish(frames[0], 0.0)

    assert report["detections"] == 0
    assert report["rejects"][0]["reason"] == "marker ID is not mapped to a robot"


def test_empty_marker_map_is_rejected():
    with pytest.raises(PoseSourceError):
        CameraPoseSource(ExecutionManager(robot_ids=("r1",)), [[1, 0, 0],
                        [0, 1, 0], [0, 0, 1]], {})


def test_config_needs_points_and_markers():
    manager = ExecutionManager(robot_ids=("r1",))
    with pytest.raises(PoseSourceError):
        CameraPoseSource.from_config(manager, {"image_points": []})
    with pytest.raises(PoseSourceError):
        CameraPoseSource.from_config(manager, {
            "image_points": [[0, 0], [1, 0], [1, 1]],
            "world_points": [[0, 0], [1, 0], [1, 1]],
            "markers": {"7": 1},
        })


def test_calibration_file_round_trip(tmp_path):
    path = tmp_path / "calibration.json"
    path.write_text(
        '{"image_points": [[0, 0], [1200, 0], [1200, 800], [0, 800]],'
        ' "world_points": [[2, 2], [5, 2], [5, 4], [2, 4]],'
        ' "markers": {"7": 1}}',
        encoding="utf-8",
    )
    config = load_calibration(path)
    source = CameraPoseSource.from_config(
        ExecutionManager(robot_ids=("r1",)), config)
    assert source.known_robots == ["r1"]
    assert source.id_to_robot == {7: 1}

    with pytest.raises(PoseSourceError):
        load_calibration(tmp_path / "missing.json")
    broken = tmp_path / "broken.json"
    broken.write_text("{not json}", encoding="utf-8")
    with pytest.raises(PoseSourceError):
        load_calibration(broken)
