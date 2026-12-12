"""Replay recorded frames through the camera pose path (section 4.3).

The camera path can run without a camera: point it at a folder of recorded
frames. Files are read in name order, one frame per tick, and the folder loops
by default.
"""

import os

IMAGE_SUFFIXES = (".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff")


class FrameReplayError(RuntimeError):
    """Raised when a replay folder cannot be used."""


class FrameReplay:
    def __init__(self, folder, loop=True):
        if not os.path.isdir(folder):
            raise FrameReplayError(f"{folder} is not a folder")
        self.folder = folder
        self.loop = loop
        self.paths = sorted(
            name for name in os.listdir(folder)
            if name.lower().endswith(IMAGE_SUFFIXES)
        )
        if not self.paths:
            raise FrameReplayError(f"no image files in {folder}")
        self.index = 0
        self.frames_read = 0
        self.exhausted = False

    def __len__(self):
        return len(self.paths)

    def read(self):
        """Return (ok, frame). Returns (False, None) when the folder ends."""

        import cv2

        if self.index >= len(self.paths):
            if not self.loop:
                self.exhausted = True
                return False, None
            self.index = 0
        path = os.path.join(self.folder, self.paths[self.index])
        self.index += 1
        frame = cv2.imread(path)
        if frame is None:
            raise FrameReplayError(f"cannot read frame {path}")
        self.frames_read += 1
        return True, frame

    def release(self):
        self.index = 0
