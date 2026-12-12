"""Recorded-frame replay tests (section 4.3 without a camera)."""

import pytest

from perception import aruco
from perception.frame_replay import FrameReplay, FrameReplayError

pytestmark = pytest.mark.skipif(
    not aruco.detector_available(),
    reason="OpenCV is not installed",
)


def _write_frames(folder, count=3):
    import cv2
    import numpy as np

    for index in range(count):
        frame = np.full((20, 20), 255, dtype=np.uint8)
        frame[5, 5] = index
        cv2.imwrite(str(folder / f"frame_{index:03d}.png"), frame)
    return count


def test_frames_are_read_in_name_order_and_loop(tmp_path):
    count = _write_frames(tmp_path)
    replay = FrameReplay(tmp_path)
    assert len(replay) == count

    values = []
    for _ in range(count + 1):
        ok, frame = replay.read()
        assert ok
        pixel = frame[5, 5]
        values.append(int(pixel[0]) if getattr(pixel, "ndim", 0) else int(pixel))

    assert values == [0, 1, 2, 0]
    assert replay.frames_read == 4


def test_a_replay_without_loop_ends(tmp_path):
    _write_frames(tmp_path, 1)
    replay = FrameReplay(tmp_path, loop=False)
    assert replay.read()[0] is True
    assert replay.read() == (False, None)
    assert replay.exhausted is True


def test_a_folder_without_frames_is_rejected(tmp_path):
    (tmp_path / "notes.txt").write_text("no images", encoding="utf-8")
    with pytest.raises(FrameReplayError):
        FrameReplay(tmp_path)
    with pytest.raises(FrameReplayError):
        FrameReplay(tmp_path / "missing")
