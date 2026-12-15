"""Camera optics arithmetic tests (section 4.3, software only)."""

import pytest

from perception.optics import (
    OpticsError,
    marker_pixels,
    pixels_per_metre,
    pixels_per_module,
    plan_optics,
)


def test_pixels_per_metre_and_per_module():
    assert pixels_per_metre(1280, 8.0) == 160.0
    assert pixels_per_module(120) == 20.0


def test_marker_pixels_uses_marker_size_and_scale():
    assert marker_pixels(0.05, 400.0) == pytest.approx(20.0)


def test_full_arena_view_cannot_reach_six_pixels_per_module():
    """Honest arithmetic: 1280 px over 11 m cannot give the plan's 6."""

    plan = plan_optics(marker_m=0.05, width_px=1280, view_m=11.0)
    assert plan["meets_target"] is False
    assert plan["pixels_per_module"] < 1.0
    assert plan["marker_needed_m"] > 0.2
    assert "cannot reach the target" in plan["note"]


def test_narrow_view_meets_the_target_with_the_planned_marker():
    plan = plan_optics(marker_m=0.05, width_px=1280, view_m=1.6)
    assert plan["meets_target"] is True
    assert plan["pixels_per_module"] >= 6.0
    assert plan["width_needed_px"] <= 1280


@pytest.mark.parametrize(
    "kwargs",
    [
        {"marker_m": 0.0},
        {"width_px": -1},
        {"view_m": 0},
        {"target": 0},
    ],
)
def test_plan_optics_rejects_bad_numbers(kwargs):
    with pytest.raises(OpticsError):
        plan_optics(**kwargs)
