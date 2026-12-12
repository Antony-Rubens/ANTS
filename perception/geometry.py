"""Marker geometry and image-to-world homography (section 4.3, software only).

No camera is needed to test this module: a synthetic marker gives four image
corners, and the functions recover the same world pose. The same functions run
on real ArUco corners from perception.aruco.
"""

import math

import numpy as np


class GeometryError(ValueError):
    """Raised when the points cannot give a usable pose."""


def wrap_angle(theta):
    """Keep an angle in [-pi, pi)."""

    return (theta + math.pi) % (2 * math.pi) - math.pi


def _as_points(points, name):
    array = np.asarray(points, dtype=float)
    if array.ndim != 2 or array.shape[1] != 2:
        raise GeometryError(f"{name} must be a list of (u, v) pairs")
    if not np.all(np.isfinite(array)):
        raise GeometryError(f"{name} contains a non-finite value")
    return array


def _normalise(points):
    """Hartley normalisation: centre on the mean and scale to unit distance."""

    centre = points.mean(axis=0)
    shifted = points - centre
    mean_distance = np.mean(np.linalg.norm(shifted, axis=1))
    if mean_distance <= 0:
        raise GeometryError("points are coincident")
    scale = math.sqrt(2.0) / mean_distance
    transform = np.array(
        [[scale, 0.0, -scale * centre[0]],
         [0.0, scale, -scale * centre[1]],
         [0.0, 0.0, 1.0]]
    )
    homogeneous = np.hstack([points, np.ones((len(points), 1))])
    return (homogeneous @ transform.T)[:, :2], transform


def homography_from_points(image_points, world_points):
    """Return the 3x3 homography from image points to world points."""

    image = _as_points(image_points, "image_points")
    world = _as_points(world_points, "world_points")
    if len(image) != len(world):
        raise GeometryError("image_points and world_points must have equal length")
    if len(image) < 4:
        raise GeometryError("at least four point pairs are needed")

    image_n, image_t = _normalise(image)
    world_n, world_t = _normalise(world)

    rows = []
    for (u, v), (x, y) in zip(image_n, world_n):
        rows.append([-u, -v, -1.0, 0.0, 0.0, 0.0, x * u, x * v, x])
        rows.append([0.0, 0.0, 0.0, -u, -v, -1.0, y * u, y * v, y])
    _u, _s, vt = np.linalg.svd(np.asarray(rows))
    normalised = vt[-1].reshape(3, 3)

    matrix = np.linalg.inv(world_t) @ normalised @ image_t
    if abs(matrix[2, 2]) < 1e-12:
        raise GeometryError("degenerate homography")
    matrix = matrix / matrix[2, 2]
    if not np.all(np.isfinite(matrix)):
        raise GeometryError("homography is not finite")
    return matrix


def apply_homography(matrix, points):
    """Map image points to world points with a 3x3 homography."""

    array = _as_points(points, "points")
    homogeneous = np.hstack([array, np.ones((len(array), 1))])
    mapped = homogeneous @ np.asarray(matrix, dtype=float).T
    depth = mapped[:, 2]
    if np.any(np.abs(depth) < 1e-12):
        raise GeometryError("point maps behind the homography")
    return mapped[:, :2] / depth[:, np.newaxis]


def reprojection_error_m(matrix, image_points, world_points):
    """Largest world error of the fitted homography, in metres."""

    mapped = apply_homography(matrix, image_points)
    world = _as_points(world_points, "world_points")
    return float(np.max(np.linalg.norm(mapped - world, axis=1)))


def marker_pose_from_corners(corners, matrix, expected_size_m=None,
                             size_tolerance=0.25):
    """Pose of one marker centre from its four image corners.

    Corner order is the OpenCV order: top-left, top-right, bottom-right,
    bottom-left. Heading runs from the bottom edge to the top edge.
    """

    if len(corners) != 4:
        raise GeometryError("a marker has four corners")
    world = apply_homography(matrix, corners)
    centre = world.mean(axis=0)

    top_mid = (world[0] + world[1]) / 2.0
    bottom_mid = (world[3] + world[2]) / 2.0
    forward = top_mid - bottom_mid
    if np.linalg.norm(forward) < 1e-9:
        raise GeometryError("marker corners are ambiguous")
    theta = math.atan2(forward[1], forward[0])

    width = (np.linalg.norm(world[1] - world[0])
             + np.linalg.norm(world[2] - world[3])) / 2.0
    height = (np.linalg.norm(world[3] - world[0])
              + np.linalg.norm(world[2] - world[1])) / 2.0
    size = (width + height) / 2.0

    if expected_size_m is not None:
        if expected_size_m <= 0:
            raise ValueError("expected_size_m must be greater than zero")
        if abs(size - expected_size_m) > size_tolerance * expected_size_m:
            raise GeometryError(
                f"marker size {size:.3f} m is not near {expected_size_m:.3f} m"
            )

    return {
        "x_m": float(centre[0]),
        "y_m": float(centre[1]),
        "theta_rad": float(theta),
        "size_m": float(size),
    }


def rover_pose_from_marker(marker, offset_m):
    """Move a marker-centre pose back to the wheel-axle midpoint."""

    offset_x, offset_y = offset_m
    theta = marker["theta_rad"]
    cos_t, sin_t = math.cos(theta), math.sin(theta)
    return {
        "x_m": float(marker["x_m"] - (offset_x * cos_t - offset_y * sin_t)),
        "y_m": float(marker["y_m"] - (offset_x * sin_t + offset_y * cos_t)),
        "theta_rad": float(wrap_angle(theta)),
    }


def synthetic_corners(pose, size_m, matrix=None):
    """Image corners of a marker at a world pose, for tests and replay.

    With no matrix, this returns world corners. With a matrix, it returns the
    image corners that a perfect camera would see.
    """

    x_m, y_m, theta = pose
    half = size_m / 2.0
    cos_t, sin_t = math.cos(theta), math.sin(theta)

    def point(forward, left):
        return [x_m + forward * cos_t - left * sin_t,
                y_m + forward * sin_t + left * cos_t]

    world = [
        point(half, -half),   # top-left
        point(half, half),    # top-right
        point(-half, half),   # bottom-right
        point(-half, -half),  # bottom-left
    ]
    if matrix is None:
        return world
    inverse = np.linalg.inv(np.asarray(matrix, dtype=float))
    return apply_homography(inverse, world)
