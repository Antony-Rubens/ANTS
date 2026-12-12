"""Camera pose source: frames -> PoseTracker -> execution manager (4.3/4.4).

The camera path is one object, so the live loop only has to hand it a frame.
Detection uses the ArUco read-out, the tracker judges age, jumps and missing
markers, and the result goes to the manager with the same robot keys the bridge
uses.
"""

import json

from perception.aruco import detect_markers, detector_available
from perception.frames import DEFAULT_MARKER_OFFSET_M, DEFAULT_MARKER_SIZE_M
from perception.poses import PoseTracker


class PoseSourceError(RuntimeError):
    """Raised when the camera path cannot be built or fed."""


class CameraPoseSource:
    def __init__(self, manager, homography, id_to_robot, tracker=None,
                 expected_size_m=None,
                 marker_offset_m=DEFAULT_MARKER_OFFSET_M):
        if not id_to_robot:
            raise PoseSourceError("marker to robot map is empty")
        self.manager = manager
        self.homography = homography
        self.id_to_robot = {int(marker): int(robot)
                            for marker, robot in id_to_robot.items()}
        self.tracker = tracker or PoseTracker()
        self.expected_size_m = (DEFAULT_MARKER_SIZE_M
                                if expected_size_m is None else expected_size_m)
        self.marker_offset_m = marker_offset_m
        self.known_robots = sorted(f"r{robot}" for robot in self.id_to_robot.values())

    def publish(self, frame, now):
        """Detect in one frame and push every pose, seen or missing."""

        if not detector_available():
            raise PoseSourceError("OpenCV is not installed")
        result = detect_markers(
            frame, self.homography, self.id_to_robot,
            expected_size_m=self.expected_size_m,
            marker_offset_m=self.marker_offset_m,
        )
        seen = set()
        for observation in result.observations:
            key = f"r{observation.robot_id}"
            pose = self.tracker.observe(
                key, observation.x_m, observation.y_m, observation.theta_rad,
                now, confidence=observation.confidence,
            )
            self.manager.update_pose(pose, now=now)
            seen.add(key)
        for key in self.known_robots:
            if key in seen:
                continue
            self.manager.update_pose(self.tracker.missing(key, now), now=now)
        return {
            "detections": len(result.observations),
            "rejects": result.rejects,
            "missing": sorted(set(self.known_robots) - seen),
        }

    @classmethod
    def from_config(cls, manager, config, tracker=None):
        """Build from the calibration record: points, plus the marker map."""

        try:
            image_points = config["image_points"]
            world_points = config["world_points"]
            markers = config["markers"]
        except (KeyError, TypeError) as exc:
            raise PoseSourceError(
                "calibration needs image_points, world_points and markers"
            ) from exc
        if len(image_points) != 4 or len(world_points) != 4:
            raise PoseSourceError("homography needs four image and four world points")
        from perception.geometry import homography_from_points

        matrix = homography_from_points(image_points, world_points)
        return cls(manager, matrix, markers, tracker=tracker)


def load_calibration(path):
    try:
        with open(path, "r", encoding="utf-8") as handle:
            return json.load(handle)
    except OSError as exc:
        raise PoseSourceError(f"cannot read calibration file {path}") from exc
    except ValueError as exc:
        raise PoseSourceError(f"calibration file {path} is not JSON") from exc


def open_camera(index=0, width=None, height=None):
    """Open one camera by index. Returns an object with read()."""

    import cv2

    capture = cv2.VideoCapture(int(index))
    if not capture.isOpened():
        capture.release()
        raise PoseSourceError(f"camera {index} did not open")
    if width:
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
    if height:
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
    return capture
