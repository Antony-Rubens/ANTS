"""ArUco read-out from one overhead frame (section 4.3, software only).

OpenCV is optional. The pose maths in perception.geometry works without it, so
the pipeline can be tested now and the camera path can be enabled when the
library and the camera are available.
"""

from dataclasses import dataclass, field

from perception.frames import (
    ARUCO_DICTIONARY,
    DEFAULT_MARKER_OFFSET_M,
    DEFAULT_MARKER_SIZE_M,
)
from perception.geometry import (
    GeometryError,
    marker_pose_from_corners,
    rover_pose_from_marker,
)

try:  # OpenCV is an optional extra; the rest of the pipeline needs numpy only.
    import cv2
except ImportError:  # pragma: no cover - depends on the machine
    cv2 = None


class DetectorUnavailable(RuntimeError):
    """Raised when OpenCV is missing but detection is requested."""


@dataclass(frozen=True)
class PoseObservation:
    robot_id: int
    marker_id: int
    x_m: float
    y_m: float
    theta_rad: float
    confidence: float = 1.0

    def as_dict(self):
        return {
            "robot_id": self.robot_id,
            "marker_id": self.marker_id,
            "x_m": round(self.x_m, 4),
            "y_m": round(self.y_m, 4),
            "theta_rad": round(self.theta_rad, 4),
            "confidence": round(self.confidence, 3),
        }


@dataclass
class DetectionResult:
    observations: list = field(default_factory=list)
    rejects: list = field(default_factory=list)

    def observation_for(self, robot_id):
        for observation in self.observations:
            if observation.robot_id == robot_id:
                return observation
        return None


def detector_available():
    return cv2 is not None


def marker_dictionary():
    """OpenCV dictionary object for the agreed DICT_4X4_50 set."""

    if cv2 is None:
        raise DetectorUnavailable("OpenCV is not installed")
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def marker_image(marker_id, pixels=200):
    """Render one marker, for a printed sheet or a synthetic test frame."""

    if cv2 is None:
        raise DetectorUnavailable("OpenCV is not installed")
    return cv2.aruco.generateImageMarker(marker_dictionary(), marker_id, pixels)


def _detect_corners(gray):
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(
            marker_dictionary(), cv2.aruco.DetectorParameters()
        )
        corners, ids, _rejected = detector.detectMarkers(gray)
    else:  # pragma: no cover - older OpenCV
        corners, ids, _rejected = cv2.aruco.detectMarkers(
            gray, marker_dictionary()
        )
    if ids is None:
        return []
    return [(int(marker_id), corner.reshape(4, 2))
            for marker_id, corner in zip(ids.flatten(), corners)]


def detect_markers(image, homography, id_to_robot, expected_size_m=None,
                   marker_offset_m=DEFAULT_MARKER_OFFSET_M,
                   size_tolerance=0.25, dictionary=ARUCO_DICTIONARY):
    """Detect markers in one frame and return world poses of the rovers.

    Rejected detections are reported with a reason. A robot is never given a
    pose from an ambiguous marker.
    """

    if cv2 is None:
        raise DetectorUnavailable("OpenCV is not installed")
    if dictionary != ARUCO_DICTIONARY:
        raise ValueError(f"only {ARUCO_DICTIONARY} is agreed")
    if expected_size_m is None:
        expected_size_m = DEFAULT_MARKER_SIZE_M

    gray = image
    if getattr(image, "ndim", 2) == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    result = DetectionResult()
    seen = {}
    for marker_id, corners in _detect_corners(gray):
        robot_id = id_to_robot.get(marker_id)
        if robot_id is None:
            result.rejects.append(
                {"marker_id": marker_id,
                 "reason": "marker ID is not mapped to a robot"}
            )
            continue
        if robot_id in seen:
            result.rejects.append(
                {"marker_id": marker_id, "robot_id": robot_id,
                 "reason": "second marker for the same robot"}
            )
            continue
        seen[robot_id] = marker_id
        try:
            marker = marker_pose_from_corners(
                corners, homography,
                expected_size_m=expected_size_m,
                size_tolerance=size_tolerance,
            )
            pose = rover_pose_from_marker(marker, marker_offset_m)
        except GeometryError as exc:
            result.rejects.append(
                {"marker_id": marker_id, "robot_id": robot_id,
                 "reason": str(exc)}
            )
            continue
        result.observations.append(
            PoseObservation(
                robot_id=robot_id,
                marker_id=marker_id,
                x_m=pose["x_m"],
                y_m=pose["y_m"],
                theta_rad=pose["theta_rad"],
            )
        )
    result.observations.sort(key=lambda observation: observation.robot_id)
    return result
