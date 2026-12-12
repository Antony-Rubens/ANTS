"""Perception latency harness (section 4.3, software only).

It measures detect-and-pose time on synthetic frames, not on the real camera.
The numbers show the compute cost of the pipeline on this laptop. Real latency
needs the camera, the lens and the arena, so the pose-age thresholds stay open
until that run happens.
"""

import argparse
import json
import math
import time

import numpy as np

from perception.aruco import detect_markers, detector_available, marker_image
from perception.frames import DEFAULT_MARKER_SIZE_M, DEFAULT_MARKER_OFFSET_M
from perception.geometry import homography_from_points, synthetic_corners
from perception.latency import summarise_latency

# A zoomed 3 m by 2 m view at 400 px per metre, so a 5 cm marker has enough
# pixels per module for the detector.
IMAGE_POINTS = [[0, 0], [1200, 0], [1200, 800], [0, 800]]
WORLD_POINTS = [[2.0, 2.0], [5.0, 2.0], [5.0, 4.0], [2.0, 4.0]]
MODULES_PER_SIDE = 6  # 4 data modules plus the 2-module border of DICT_4X4_50


def pixels_per_module(marker_pixels):
    if marker_pixels <= 0:
        raise ValueError("marker_pixels must be greater than zero")
    return marker_pixels / MODULES_PER_SIDE


def camera_matrix():
    return homography_from_points(IMAGE_POINTS, WORLD_POINTS)


def _render(marker_id, pose, matrix, size_m, width=1200, height=800):
    import cv2

    marker = marker_image(marker_id, 200)
    corners = np.array(synthetic_corners(pose, size_m, matrix), dtype=np.float32)
    source = np.array([[0, 0], [199, 0], [199, 199], [0, 199]], dtype=np.float32)
    transform = cv2.getPerspectiveTransform(source, corners)
    warped = cv2.warpPerspective(marker, transform, (width, height),
                                 borderValue=255)
    return np.minimum(np.full((height, width), 255, dtype=np.uint8), warped)


def synthetic_sequence(count=200, marker_ids=(7,), size_m=DEFAULT_MARKER_SIZE_M):
    """Frames with known marker poses, for a latency and accuracy check."""

    if not detector_available():
        raise RuntimeError("OpenCV is required for the perception benchmark")
    matrix = camera_matrix()
    frames = []
    truth = []
    for index in range(count):
        image = np.full((800, 1200), 255, dtype=np.uint8)
        poses = {}
        for slot, marker_id in enumerate(marker_ids):
            pose = (
                3.2 + 0.25 * math.sin(index / 20.0 + slot),
                3.0 + 0.35 * slot,
                math.radians(10.0 * math.sin(index / 15.0)),
            )
            poses[marker_id] = pose
            image = np.minimum(
                image, _render(marker_id, pose, matrix, size_m)
            )
        frames.append(image)
        truth.append(poses)
    return matrix, frames, truth


def measure(frames, matrix, id_to_robot, truth=None,
            expected_size_m=DEFAULT_MARKER_SIZE_M):
    """Time detect_markers on each frame and compare with the truth pose."""

    samples = []
    detections = 0
    rejects = 0
    max_error_m = 0.0
    max_heading_error_rad = 0.0

    for index, frame in enumerate(frames):
        started = time.perf_counter()
        result = detect_markers(
            frame, matrix, id_to_robot,
            expected_size_m=expected_size_m,
            marker_offset_m=DEFAULT_MARKER_OFFSET_M,
        )
        samples.append(time.perf_counter() - started)
        detections += len(result.observations)
        rejects += len(result.rejects)
        if truth is None:
            continue
        for observation in result.observations:
            pose = truth[index].get(observation.marker_id)
            if pose is None:
                continue
            error = math.hypot(observation.x_m + DEFAULT_MARKER_OFFSET_M[0]
                               * math.cos(pose[2]) - pose[0],
                               observation.y_m + DEFAULT_MARKER_OFFSET_M[0]
                               * math.sin(pose[2]) - pose[1])
            heading = (observation.theta_rad - pose[2] + math.pi) % (
                2 * math.pi) - math.pi
            max_error_m = max(max_error_m, error)
            max_heading_error_rad = max(max_heading_error_rad, abs(heading))

    summary = summarise_latency(samples)
    return {
        "frames": len(frames),
        "detections": detections,
        "rejects": rejects,
        "summary_ms": {
            "median": round(summary["median_s"] * 1000, 3),
            "p95": round(summary["p95_s"] * 1000, 3),
            "p99": round(summary["p99_s"] * 1000, 3),
            "max": round(summary["max_s"] * 1000, 3),
        },
        "enough_samples": summary["enough_samples"],
        "max_position_error_m": round(max_error_m, 4),
        "max_heading_error_rad": round(max_heading_error_rad, 4),
        "evidence_level": "L2 — synthetic frames on this laptop",
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="ANTS perception latency check")
    parser.add_argument("--frames", type=int, default=200)
    parser.add_argument("--markers", type=int, default=1,
                        help="1 to 3 markers per frame")
    args = parser.parse_args(argv)

    if not 1 <= args.markers <= 3:
        parser.error("--markers must be 1 to 3")
    if args.frames < 1:
        parser.error("--frames must be at least 1")

    marker_ids = tuple(range(7, 7 + args.markers))
    matrix, frames, truth = synthetic_sequence(args.frames, marker_ids)
    report = measure(frames, matrix, {marker: index + 1
                                      for index, marker in enumerate(marker_ids)},
                     truth=truth)
    report["markers"] = args.markers
    report["marker_pixels"] = 0.05 * 400
    report["pixels_per_module"] = round(pixels_per_module(0.05 * 400), 2)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
