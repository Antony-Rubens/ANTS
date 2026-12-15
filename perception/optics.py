"""Camera optics check for ArUco markers (section 4.3, software only).

The plan asks for about 6 pixels per module in captured footage. That number
depends on the camera resolution, the view width on the floor and the printed
marker size, not on the detector. This module does the arithmetic before any
camera is bought, so the marker size and the mount height are chosen from a
measurement and not by guess.
"""

MODULES_PER_SIDE = 6  # 4 data modules plus the 2-module border of DICT_4X4_50


class OpticsError(ValueError):
    """Raised when a value cannot give a usable optics plan."""


def _positive(value, name):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise OpticsError(f"{name} must be a number")
    if value != value or value in (float("inf"), float("-inf")) or value <= 0:
        raise OpticsError(f"{name} must be finite and greater than zero")
    return float(value)


def pixels_per_metre(sensor_pixels, view_m):
    """Ground pixels per metre for a sensor width and a view width."""

    return _positive(sensor_pixels, "sensor_pixels") / _positive(view_m, "view_m")


def pixels_per_module(marker_pixels):
    """Pixels per marker module for a marker that is this many pixels wide."""

    return _positive(marker_pixels, "marker_pixels") / MODULES_PER_SIDE


def marker_pixels(marker_m, pixels_m):
    """Marker width in pixels for a marker size in metres."""

    return _positive(marker_m, "marker_m") * _positive(pixels_m, "pixels_per_metre")


def plan_optics(marker_m=0.05, width_px=1280, view_m=11.0, target=6.0):
    """Return the pixel budget and what has to change to reach the target.

    `view_m` is the width of the floor area the camera must see. The result
    states the marker width needed at this resolution and the resolution needed
    at this marker size, so the choice is explicit.
    """

    marker_m = _positive(marker_m, "marker_m")
    width_px = _positive(width_px, "width_px")
    view_m = _positive(view_m, "view_m")
    target = _positive(target, "target")

    pixels_m = pixels_per_metre(width_px, view_m)
    marker_px = marker_pixels(marker_m, pixels_m)
    per_module = pixels_per_module(marker_px)

    needed_marker_m = target * MODULES_PER_SIDE / pixels_m
    needed_width_px = target * MODULES_PER_SIDE / marker_m * view_m

    return {
        "marker_m": round(marker_m, 4),
        "width_px": int(width_px),
        "view_m": round(view_m, 3),
        "pixels_per_metre": round(pixels_m, 2),
        "marker_pixels": round(marker_px, 2),
        "pixels_per_module": round(per_module, 2),
        "target_pixels_per_module": round(target, 2),
        "meets_target": per_module >= target,
        "marker_needed_m": round(needed_marker_m, 4),
        "width_needed_px": int(round(needed_width_px)),
        "note": (
            "target met with this marker and view"
            if per_module >= target
            else (
                "a single camera cannot reach the target over this view: "
                f"use a marker of {needed_marker_m:.3f} m or more, "
                f"or a sensor {int(round(needed_width_px))} px wide, "
                "or narrow the view"
            )
        ),
        "evidence_level": "L0 - arithmetic only, no camera measured",
    }


def main(argv=None):
    import argparse
    import json

    parser = argparse.ArgumentParser(description="ANTS camera optics check")
    parser.add_argument("--marker", type=float, default=0.05,
                        help="printed marker side in metres")
    parser.add_argument("--width-px", type=int, default=1280,
                        help="sensor width in pixels")
    parser.add_argument("--view", type=float, default=11.0,
                        help="floor view width in metres")
    parser.add_argument("--target", type=float, default=6.0,
                        help="target pixels per module")
    args = parser.parse_args(argv)
    print(json.dumps(plan_optics(args.marker, args.width_px, args.view,
                                 args.target), indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
