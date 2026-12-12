"""Perception latency harness tests (synthetic frames only)."""

import pytest

from perception import aruco
from perception.benchmark import (
    measure,
    pixels_per_module,
    synthetic_sequence,
)

pytestmark = pytest.mark.skipif(
    not aruco.detector_available(),
    reason="OpenCV is not installed",
)


def test_pixels_per_module_uses_six_modules():
    assert pixels_per_module(60) == 10.0
    with pytest.raises(ValueError):
        pixels_per_module(0)


def test_synthetic_run_measures_latency_and_pose_error():
    matrix, frames, truth = synthetic_sequence(5, (7,))
    report = measure(frames, matrix, {7: "r1"}, truth=truth)

    assert report["frames"] == 5
    assert report["detections"] == 5
    assert report["rejects"] == 0
    assert report["summary_ms"]["median"] >= 0
    assert report["max_position_error_m"] < 0.01
    assert report["max_heading_error_rad"] < 0.05
    assert report["enough_samples"] is False


def test_three_marker_run_detects_each_robot():
    matrix, frames, truth = synthetic_sequence(3, (7, 8, 9))
    report = measure(frames, matrix, {7: "r1", 8: "r2", 9: "r3"}, truth=truth)
    assert report["detections"] == 9
