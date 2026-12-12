"""Geometry tests for the section 4.3 pose pipeline (software only)."""

import math

import numpy as np
import pytest

from perception.frames import DEFAULT_MARKER_OFFSET_M, jump_limit_m
from perception.geometry import (
    GeometryError,
    apply_homography,
    homography_from_points,
    marker_pose_from_corners,
    reprojection_error_m,
    rover_pose_from_marker,
    synthetic_corners,
    wrap_angle,
)


def test_homography_recovers_a_known_affine_map():
    # A camera looking down at 10 pixels per metre, with the image origin
    # shifted by a margin.
    image = [[0, 0], [1700, 0], [1700, 1100], [0, 1100]]
    world = [[8.0, 5.5], [9.7, 5.5], [9.7, 4.4], [8.0, 4.4]]
    matrix = homography_from_points(image, world)

    mapped = apply_homography(matrix, [[850, 550], [0, 0]])
    assert mapped[0] == pytest.approx([8.85, 4.95], abs=1e-6)
    assert mapped[1] == pytest.approx([8.0, 5.5], abs=1e-6)
    assert reprojection_error_m(matrix, image, world) < 1e-6


def test_homography_needs_four_non_collinear_points():
    with pytest.raises(GeometryError):
        homography_from_points([[0, 0], [1, 0], [1, 1]], [[0, 0], [1, 0], [1, 1]])
    with pytest.raises(GeometryError):
        homography_from_points(
            [[0, 0], [1, 0], [2, 0], [3, 0]],
            [[0, 0], [1, 0], [2, 0], [3, 0]],
        )


def test_marker_pose_round_trip_through_the_camera():
    image = [[0, 0], [1700, 0], [1700, 1100], [0, 1100]]
    world = [[8.0, 5.5], [9.7, 5.5], [9.7, 4.4], [8.0, 4.4]]
    matrix = homography_from_points(image, world)

    pose = (5.2, 3.4, 0.7)
    corners = synthetic_corners(pose, 0.05, matrix)
    marker = marker_pose_from_corners(corners, matrix, expected_size_m=0.05)

    assert marker["x_m"] == pytest.approx(pose[0], abs=1e-6)
    assert marker["y_m"] == pytest.approx(pose[1], abs=1e-6)
    assert marker["theta_rad"] == pytest.approx(pose[2], abs=1e-6)
    assert marker["size_m"] == pytest.approx(0.05, abs=1e-6)

    rover = rover_pose_from_marker(marker, DEFAULT_MARKER_OFFSET_M)
    assert rover["x_m"] == pytest.approx(pose[0] - 0.035 * math.cos(0.7), abs=1e-6)
    assert rover["y_m"] == pytest.approx(pose[1] - 0.035 * math.sin(0.7), abs=1e-6)
    assert rover["theta_rad"] == pytest.approx(pose[2], abs=1e-6)


def test_wrong_marker_size_is_rejected():
    matrix = np.eye(3)
    corners = synthetic_corners((5.0, 3.0, 0.0), 0.10)
    with pytest.raises(GeometryError):
        marker_pose_from_corners(corners, matrix, expected_size_m=0.05)


def test_jump_limit_scales_with_speed_and_frame_interval():
    assert jump_limit_m(0.3, 1 / 30, 2.0) == pytest.approx(0.02)
    assert jump_limit_m(0.6, 1 / 30, 2.0) == pytest.approx(0.04)
    with pytest.raises(ValueError):
        jump_limit_m(0, 1 / 30)
    with pytest.raises(ValueError):
        jump_limit_m(0.3, 0)


def test_wrap_angle_keeps_pi_negative():
    assert wrap_angle(3 * math.pi) == pytest.approx(-math.pi)
    assert wrap_angle(-math.pi / 2) == pytest.approx(-math.pi / 2)
