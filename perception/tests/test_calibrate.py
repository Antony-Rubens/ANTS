"""Camera calibration tool tests (section 4.3, software only).

The intrinsic test projects a synthetic chessboard with a known camera matrix.
That checks this module's validation and results without a camera. A real RMS
error and a real distortion model need the mounted camera.
"""

import json

import numpy as np
import pytest

from perception.calibrate import (
    CalibrationError,
    calibrate_points,
    camera_points,
    detect_views,
    homography_record,
    load_images,
    write_record,
)

cv2 = pytest.importorskip("cv2")


def _synthetic_views(fx=800.0, views=6, pattern=(7, 5), square_m=0.03):
    width, height = 1280, 720
    matrix = np.array([[fx, 0, width / 2], [0, fx, height / 2], [0, 0, 1]],
                      dtype=float)
    object_points = camera_points(pattern, square_m)
    images = []
    for index in range(views):
        rvec = np.array([0.2 * (index % 3) - 0.2, 0.15 * (index % 2), 0.0])
        tvec = np.array([-0.05 * index, 0.02 * index, 0.7])
        projected, _ = cv2.projectPoints(
            object_points, rvec, tvec, matrix, np.zeros(5)
        )
        images.append((object_points, projected.reshape(-1, 2)))
    return images, (width, height), fx


def test_calibrate_points_recovers_the_focal_length():
    views, image_size, fx = _synthetic_views()
    result = calibrate_points(views, image_size)
    assert result["views"] == 6
    assert result["rms_px"] < 0.01
    recovered = result["camera_matrix"][0][0]
    assert recovered == pytest.approx(fx, rel=0.02)
    assert len(result["distortion"]) >= 4


def test_calibrate_points_needs_enough_views():
    views, image_size, _fx = _synthetic_views(views=2)
    with pytest.raises(CalibrationError, match="at least 3 views"):
        calibrate_points(views, image_size)


def test_calibrate_points_rejects_bad_input():
    views, image_size, _fx = _synthetic_views()
    with pytest.raises(CalibrationError, match="unequal"):
        calibrate_points(
            [(views[0][0], views[0][1][:-1])] + views[1:3], image_size
        )
    with pytest.raises(CalibrationError, match="point pair"):
        calibrate_points([("a", "b")] + views[1:3], image_size)
    with pytest.raises(CalibrationError, match="image_size"):
        calibrate_points(views, (0, 0))


def test_homography_record_is_readable_by_the_pose_source():
    image_points = [[0, 0], [1200, 0], [1200, 800], [0, 800]]
    world_points = [[2.0, 2.0], [5.0, 2.0], [5.0, 4.0], [2.0, 4.0]]
    record = homography_record(image_points, world_points, {7: 1})
    assert record["reprojection_error_m"] < 1e-6
    assert record["markers"] == {"7": 1}

    from backend.app.rover_manager import RoverManager
    from perception.camera_source import CameraPoseSource

    manager = RoverManager()
    manager.register_rover(1)
    source = CameraPoseSource.from_config(manager, record)
    assert source.known_robots == ["r1"]


def test_homography_record_rejects_a_large_error():
    # Four points always fit exactly, so a fifth measured point tests the error.
    image_points = [[0, 0], [1200, 0], [1200, 800], [0, 800], [600, 400]]
    world_points = [[2.0, 2.0], [5.0, 2.0], [5.0, 4.0], [2.0, 4.0], [3.9, 3.1]]
    with pytest.raises(CalibrationError, match="reprojection"):
        homography_record(image_points, world_points, {7: 1}, max_error_m=0.02)


def test_homography_record_needs_a_marker_map():
    points = [[0, 0], [1, 0], [1, 1], [0, 1]]
    with pytest.raises(CalibrationError, match="markers"):
        homography_record(points, points, {})


def test_write_record_round_trips(tmp_path):
    points = [[0, 0], [1, 0], [1, 1], [0, 1]]
    record = homography_record(points, points, {7: 1})
    path = write_record(tmp_path / "config" / "record.json", record)
    with open(path, encoding="utf-8") as handle:
        assert json.load(handle)["markers"] == {"7": 1}


def test_load_images_needs_a_folder(tmp_path):
    with pytest.raises(CalibrationError, match="not a folder"):
        load_images(str(tmp_path / "missing"))
    with pytest.raises(CalibrationError, match="no image files"):
        load_images(str(tmp_path))


def test_detect_views_reports_no_chessboard(tmp_path):
    blank = np.full((120, 160), 255, dtype=np.uint8)
    views, image_size = detect_views([blank])
    assert views == []
    assert image_size == (160, 120)
    with pytest.raises(CalibrationError, match="no frames"):
        detect_views([])
