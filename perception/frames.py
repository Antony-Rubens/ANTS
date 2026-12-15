"""Shared world frame and marker geometry (section 4.3, software only).

The frame rules come from the project plan: origin at a defined arena corner,
+X along the long side, +Y along the short side, +theta counter-clockwise from
+X, metres and radians. The same definition is used by planning/maps.py, so the
dashboard, the planner and the pose pipeline share one frame.
"""

import math

WORLD_FRAME = {
    "frame_id": "ants-world-v1",
    "origin": "arena corner, long side on +X",
    "x_axis": "+X along the 17-cell long side",
    "y_axis": "+Y along the 11-cell short side",
    "theta": "counter-clockwise from +X, radians",
    "units": "metres",
}

ARUCO_DICTIONARY = "DICT_4X4_50"
DEFAULT_MARKER_SIZE_M = 0.05
# Marker centre sits ahead of the wheel-axle midpoint, which is the rover
# reference point. Measure this on the real rover before physical use.
DEFAULT_MARKER_OFFSET_M = (0.035, 0.0)
DEFAULT_MAX_SPEED_M_S = 0.25  # Zeroth review: speed limit about 0.25 m/s
DEFAULT_FRAME_INTERVAL_S = 1.0 / 30.0


def jump_limit_m(max_speed_m_s=DEFAULT_MAX_SPEED_M_S,
                 frame_interval_s=DEFAULT_FRAME_INTERVAL_S,
                 margin=2.0):
    """Largest believable move between two frames, in metres.

    The limit comes from speed times frame interval times a margin. It is not a
    fixed magic threshold, so a faster rover or a slower camera changes it.
    """

    for name, value in (("max_speed_m_s", max_speed_m_s),
                        ("frame_interval_s", frame_interval_s),
                        ("margin", margin)):
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            raise ValueError(f"{name} must be a number")
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and greater than zero")
    return float(max_speed_m_s * frame_interval_s * margin)
