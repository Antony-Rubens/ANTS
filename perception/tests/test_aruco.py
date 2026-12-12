"""ArUco path tests. They are skipped when OpenCV is not installed."""

import math

import numpy as np
import pytest

from perception import aruco
from perception.geometry import homography_from_points, synthetic_corners

pytestmark = pytest.mark.skipif(
    not aruco.detector_available(),
    reason="OpenCV is not installed",
)

# A zoomed view of a 3 m by 2 m part of the arena at 400 px per metre, so a
# 5 cm marker is 20 px wide and the detector has enough pixels per module.
IMAGE_POINTS = [[0, 0], [1200, 0], [1200, 800], [0, 800]]
WORLD_POINTS = [[2.0, 2.0], [5.0, 2.0], [5.0, 4.0], [2.0, 4.0]]


def camera_matrix():
    return homography_from_points(IMAGE_POINTS, WORLD_POINTS)


def render(marker_id, marker_pose, matrix, size_m=0.05, width=1200, height=800):
    """Draw one marker into a white frame at a known world pose."""

    marker = aruco.marker_image(marker_id, 200)
    corners = np.array(
        synthetic_corners(marker_pose, size_m, matrix), dtype=np.float32
    )
    source = np.array([[0, 0], [199, 0], [199, 199], [0, 199]], dtype=np.float32)
    transform = aruco.cv2.getPerspectiveTransform(source, corners)
    warped = aruco.cv2.warpPerspective(
        marker, transform, (width, height), borderValue=255
    )
    return np.minimum(np.full((height, width), 255, dtype=np.uint8), warped)


def test_marker_is_detected_and_placed_in_the_world():
    matrix = camera_matrix()
    pose = (3.5, 3.0, 0.3)
    image = render(7, pose, matrix)

    result = aruco.detect_markers(
        image, matrix, {7: 2}, expected_size_m=0.05, marker_offset_m=(0.0, 0.0)
    )

    assert result.rejects == []
    observation = result.observation_for(2)
    assert observation is not None
    assert observation.x_m == pytest.approx(pose[0], abs=0.01)
    assert observation.y_m == pytest.approx(pose[1], abs=0.01)
    error = (observation.theta_rad - pose[2] + math.pi) % (2 * math.pi) - math.pi
    assert abs(error) < 0.05


def test_marker_offset_moves_the_pose_to_the_wheel_axle():
    matrix = camera_matrix()
    pose = (3.5, 3.0, 0.0)
    image = render(7, pose, matrix)

    result = aruco.detect_markers(
        image, matrix, {7: 2}, expected_size_m=0.05,
        marker_offset_m=(0.035, 0.0),
    )
    observation = result.observation_for(2)
    assert observation.x_m == pytest.approx(pose[0] - 0.035, abs=0.01)


def test_unknown_marker_id_is_rejected():
    matrix = camera_matrix()
    image = render(9, (3.5, 3.0, 0.0), matrix)

    result = aruco.detect_markers(image, matrix, {7: 2}, expected_size_m=0.05)
    assert result.observations == []
    assert result.rejects[0]["marker_id"] == 9
    assert "not mapped" in result.rejects[0]["reason"]


def test_empty_frame_gives_no_observation():
    result = aruco.detect_markers(
        np.full((480, 640), 255, dtype=np.uint8), camera_matrix(), {7: 2}
    )
    assert result.observations == []
    assert result.rejects == []


def test_wrong_marker_size_is_rejected():
    matrix = camera_matrix()
    image = render(7, (3.5, 3.0, 0.0), matrix, size_m=0.10)
    result = aruco.detect_markers(
        image, matrix, {7: 2}, expected_size_m=0.05
    )
    assert result.observations == []
    assert "marker size" in result.rejects[0]["reason"]


def test_missing_opencv_message_when_detector_is_used_without_it(monkeypatch):
    monkeypatch.setattr(aruco, "cv2", None)
    with pytest.raises(aruco.DetectorUnavailable):
        aruco.detect_markers(None, None, {})
