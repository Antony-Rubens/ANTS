"""One pose feeder for a camera or a recorded-frame folder (4.3).

The live stack and the demo both need the same thing: read a frame, detect,
track, publish. This module owns that loop so neither caller repeats it.
"""

from perception.camera_source import CameraPoseSource, open_camera
from perception.frame_replay import FrameReplay
from perception.poses import VALID, PoseMessage


class PoseFeeder:
    def __init__(self, manager, pose_source, camera=None, frames=None,
                 capture=None):
        if camera is not None and frames is not None:
            raise ValueError("choose a camera or a frame folder, not both")
        if capture is None and camera is None and frames is None:
            raise ValueError("a feeder needs a camera, a frame folder or a capture")
        if not isinstance(pose_source, CameraPoseSource):
            raise TypeError("pose_source must be a CameraPoseSource")
        self.manager = manager
        self.pose_source = pose_source
        self.camera_index = camera
        self.frames_folder = frames
        self._capture = capture
        self.pose_updates = 0
        self.camera_errors = 0

    def open(self):
        if self._capture is not None:
            return self
        if self.frames_folder is not None:
            self._capture = FrameReplay(self.frames_folder)
        else:
            self._capture = open_camera(self.camera_index)
        return self

    def update(self, now):
        """Read one frame and publish every pose. Returns a small report."""

        if self._capture is None:
            self.open()
        ok, frame = self._capture.read()
        if not ok or frame is None:
            self.camera_errors += 1
            return None
        report = self.pose_source.publish(frame, now)
        self.pose_updates += len(self.pose_source.known_robots)
        return report

    def close(self):
        capture, self._capture = self._capture, None
        if capture is not None:
            capture.release()


class StaticPoseFeeder:
    """A fixed pose with no camera, for bench tests only.

    The demo and the live stack never build this. A test that needs a valid
    pose without a camera asks for it by name.
    """

    def __init__(self, positions=None):
        self.positions = dict(positions or {})
        self.manager = None

    def bind(self, manager):
        self.manager = manager
        return self

    def update(self, now):
        if self.manager is None:
            raise RuntimeError("bind a manager before the first update")
        for key in sorted(self.manager.rovers):
            x_m, y_m, theta = self.positions.get(key, (0.0, 0.0, 0.0))
            self.manager.update_pose(
                PoseMessage(robot_id=key, x_m=x_m, y_m=y_m, theta_rad=theta,
                            t_host_acq=now, frame_seq=1, validity=VALID),
                now=now,
            )
        return None

    def close(self):
        return None
