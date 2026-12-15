"""Camera calibration tool (section 4.3, software only).

Two jobs, both needed before the overhead camera can publish poses:

- Intrinsic calibration from chessboard images: writes the camera matrix, the
  distortion coefficients and the RMS error.
- Homography record from four measured image and world points: writes the file
  that `perception.camera_source` reads, and reports the error in metres.

The maths runs on any machine. The images must come from the camera once it is
mounted; nothing here claims a measured result.
"""

import json
import os

import numpy as np

IMAGE_SUFFIXES = (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff")
MIN_VIEWS = 3


class CalibrationError(RuntimeError):
    """Raised when a calibration cannot be done or the input is not usable."""


def camera_points(pattern_size, square_m, dtype=np.float64):
    """Object points of a chessboard on the z = 0 plane, in metres."""

    cols, rows = _pattern(pattern_size)
    square_m = _positive(square_m, "square_m")
    points = np.zeros((rows * cols, 3), dtype=dtype)
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    points[:, :2] = grid * square_m
    return points


def _pattern(pattern_size):
    try:
        cols, rows = pattern_size
    except (TypeError, ValueError):
        raise CalibrationError("pattern_size must be (columns, rows)") from None
    if not (isinstance(cols, int) and isinstance(rows, int)):
        raise CalibrationError("pattern_size must hold two integers")
    if cols < 2 or rows < 2:
        raise CalibrationError("a chessboard needs at least 2 by 2 corners")
    return cols, rows


def _positive(value, name):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise CalibrationError(f"{name} must be a number")
    if not np.isfinite(value) or value <= 0:
        raise CalibrationError(f"{name} must be finite and greater than zero")
    return float(value)


def calibrate_points(views, image_size, square_m=0.03, min_views=MIN_VIEWS):
    """Calibrate from per-view object and image points.

    `views` is a list of (object_points, image_points) pairs. This is the part
    of the job that does not depend on a chessboard detector, so it can be
    tested with synthetic projections.
    """

    import cv2

    if len(views) < min_views:
        raise CalibrationError(
            f"need at least {min_views} views, got {len(views)}"
        )
    try:
        width, height = image_size
    except (TypeError, ValueError):
        raise CalibrationError("image_size must be (width, height)") from None
    if width < 1 or height < 1:
        raise CalibrationError("image_size must be positive")

    objects = []
    images = []
    for index, view in enumerate(views):
        try:
            object_points, image_points = view
            object_array = np.asarray(object_points, dtype=np.float64)
            image_array = np.asarray(image_points, dtype=np.float64)
        except (TypeError, ValueError):
            raise CalibrationError(f"view {index} is not a point pair") from None
        if object_array.ndim != 2 or object_array.shape[1] != 3:
            raise CalibrationError(f"view {index} object points must be (N, 3)")
        if image_array.ndim != 2 or image_array.shape[1] != 2:
            raise CalibrationError(f"view {index} image points must be (N, 2)")
        if len(object_array) != len(image_array):
            raise CalibrationError(f"view {index} has unequal point counts")
        if len(object_array) < 4:
            raise CalibrationError(f"view {index} needs at least four points")
        if not (np.all(np.isfinite(object_array))
                and np.all(np.isfinite(image_array))):
            raise CalibrationError(f"view {index} holds a non-finite value")
        objects.append(object_array.reshape(-1, 1, 3))
        images.append(image_array.reshape(-1, 1, 2))

    rms, matrix, distortion, _rvecs, _tvecs = cv2.calibrateCamera(
        objects, images, (int(width), int(height)), None, None
    )
    if not np.all(np.isfinite(matrix)):
        raise CalibrationError("camera matrix is not finite")
    return {
        "image_size": [int(width), int(height)],
        "square_m": float(square_m),
        "views": len(views),
        "rms_px": round(float(rms), 4),
        "camera_matrix": [[float(value) for value in row] for row in matrix],
        "distortion": [float(value) for value in distortion.reshape(-1)],
        "evidence_level": "L2 - arithmetic on the given points, no camera measured",
    }


def detect_views(frames, pattern_size=(7, 5), square_m=0.03):
    """Find chessboard corners in frames. Returns (views, image_size)."""

    import cv2

    cols, rows = _pattern(pattern_size)
    square_m = _positive(square_m, "square_m")
    object_points = camera_points(pattern_size, square_m)
    views = []
    image_size = None
    for index, frame in enumerate(frames):
        gray = frame
        if getattr(frame, "ndim", 2) == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if image_size is None:
            height, width = gray.shape[:2]
            image_size = (width, height)
        if hasattr(cv2, "findChessboardCornersSB"):
            found, corners = cv2.findChessboardCornersSB(
                gray, (cols, rows),
                flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
            )
        else:  # pragma: no cover - older OpenCV
            found, corners = cv2.findChessboardCorners(
                gray, (cols, rows), None
            )
        if found:
            views.append((object_points, corners.reshape(-1, 2)))
    if image_size is None:
        raise CalibrationError("no frames to calibrate from")
    return views, image_size


def load_images(folder):
    """Read every image in a folder in name order."""

    import cv2

    if not os.path.isdir(folder):
        raise CalibrationError(f"{folder} is not a folder")
    names = sorted(
        name for name in os.listdir(folder)
        if name.lower().endswith(IMAGE_SUFFIXES)
    )
    if not names:
        raise CalibrationError(f"no image files in {folder}")
    frames = []
    for name in names:
        frame = cv2.imread(os.path.join(folder, name))
        if frame is None:
            raise CalibrationError(f"cannot read image {name}")
        frames.append(frame)
    return frames


def homography_record(image_points, world_points, markers,
                      max_error_m=0.02):
    """Build the record that `perception.camera_source` reads."""

    from perception.geometry import (
        GeometryError,
        homography_from_points,
        reprojection_error_m,
    )

    if not markers:
        raise CalibrationError("markers must map at least one marker to a robot")
    try:
        matrix = homography_from_points(image_points, world_points)
        error = reprojection_error_m(matrix, image_points, world_points)
    except GeometryError as exc:
        raise CalibrationError(str(exc)) from exc
    if error > max_error_m:
        raise CalibrationError(
            f"reprojection error {error:.3f} m is above the {max_error_m:.3f} m limit"
        )
    return {
        "frame_id": "ants-world-v1",
        "image_points": [[float(u), float(v)] for u, v in image_points],
        "world_points": [[float(x), float(y)] for x, y in world_points],
        "markers": {str(int(marker)): int(robot)
                    for marker, robot in markers.items()},
        "homography": [[float(value) for value in row] for row in matrix],
        "reprojection_error_m": round(float(error), 4),
        "evidence_level": "L2 - points from a survey, not a camera run",
    }


def write_record(path, record):
    folder = os.path.dirname(os.path.abspath(path))
    os.makedirs(folder, exist_ok=True)
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(record, handle, indent=2)
        handle.write("\n")
    return path


def main(argv=None):
    import argparse

    parser = argparse.ArgumentParser(description="ANTS camera calibration")
    parser.add_argument("--images", help="folder of chessboard images")
    parser.add_argument("--pattern", default="7x5",
                        help="inner corners as COLSxROWS, default 7x5")
    parser.add_argument("--square", type=float, default=0.03,
                        help="chessboard square in metres, default 0.03")
    parser.add_argument("--out", default="config/camera_calibration.json")
    parser.add_argument("--homography", action="store_true",
                        help="build the pose record from four point pairs")
    parser.add_argument("--image-points", default="",
                        help="u,v pairs separated by ';'")
    parser.add_argument("--world-points", default="",
                        help="x,y pairs in metres separated by ';'")
    parser.add_argument("--markers", default="7:1,8:2,9:3",
                        help="marker:robot pairs, default 7:1,8:2,9:3")
    args = parser.parse_args(argv)

    def pairs(text, name):
        try:
            return [[float(value) for value in pair.split(",")]
                    for pair in text.split(";") if pair.strip()]
        except ValueError:
            raise SystemExit(f"{name} must look like '100,200;300,400'") from None

    if args.homography:
        markers = {}
        for pair in args.markers.split(","):
            marker, robot = pair.split(":")
            markers[int(marker)] = int(robot)
        record = homography_record(
            pairs(args.image_points, "--image-points"),
            pairs(args.world_points, "--world-points"),
            markers,
        )
        print(json.dumps({"out": write_record(args.out, record),
                          "reprojection_error_m": record["reprojection_error_m"]},
                         indent=2))
        return 0

    if not args.images:
        parser.error("--images is needed for an intrinsic calibration")
    cols, rows = (int(value) for value in args.pattern.lower().split("x"))
    frames = load_images(args.images)
    views, image_size = detect_views(frames, (cols, rows), args.square)
    record = calibrate_points(views, image_size, args.square)
    record["images"] = len(frames)
    record["square_count"] = [cols, rows]
    print(json.dumps({"out": write_record(args.out, record),
                      "views": record["views"],
                      "rms_px": record["rms_px"]}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
