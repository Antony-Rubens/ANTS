"""Pose message and quality tests for section 4.3."""

import pytest

from perception.poses import (
    DEGRADED,
    INVALID,
    STALE,
    VALID,
    PoseTracker,
    QualityThresholds,
)
from perception.latency import summarise_latency


def test_pose_message_has_the_agreed_fields():
    tracker = PoseTracker()
    pose = tracker.observe(1, 2.0, 3.0, 0.5, now=10.0)
    payload = pose.as_dict()
    assert set(payload) == {
        "robot_id", "x_m", "y_m", "theta_rad", "t_host_acq",
        "frame_seq", "validity", "confidence", "reason",
    }
    assert payload["validity"] == VALID
    assert payload["frame_seq"] == 1


def test_missing_marker_ages_to_degraded_then_stale():
    tracker = PoseTracker()
    tracker.observe(1, 2.0, 3.0, 0.0, now=0.0)

    assert tracker.missing(1, 0.19).validity == VALID
    assert tracker.missing(1, 0.25).validity == DEGRADED
    assert tracker.missing(1, 0.70).validity == STALE
    # A stale pose keeps its old time; it is never shown as a new observation.
    assert tracker.current(1).t_host_acq == 0.0


def test_hysteresis_stops_validity_flicker():
    tracker = PoseTracker()
    tracker.observe(1, 0.0, 0.0, 0.0, now=0.0)
    assert tracker.missing(1, 0.21).validity == DEGRADED
    assert tracker.missing(1, 0.17).validity == DEGRADED
    assert tracker.missing(1, 0.10).validity == VALID


def test_implausible_jump_is_reported_invalid():
    tracker = PoseTracker(max_jump_m=0.02)
    tracker.observe(1, 1.0, 1.0, 0.0, now=0.0)
    jumped = tracker.observe(1, 1.5, 1.0, 0.0, now=1 / 30)
    assert jumped.validity == INVALID
    assert "jump" in jumped.reason

    normal = tracker.observe(1, 1.51, 1.0, 0.0, now=2 / 30)
    assert normal.validity == VALID


def test_first_missing_frame_is_invalid_not_a_zero_pose():
    tracker = PoseTracker()
    message = tracker.observe(2, 0.0, 0.0, 0.0, now=1.0)
    assert message.validity == VALID
    other = tracker.missing(9, 1.0)
    assert other.validity == INVALID
    assert other.reason


def test_pose_values_must_be_finite_and_confidence_in_range():
    tracker = PoseTracker()
    with pytest.raises(ValueError):
        tracker.observe(1, float("nan"), 0.0, 0.0, now=0.0)
    with pytest.raises(ValueError):
        tracker.observe(1, 0.0, 0.0, 0.0, now=0.0, confidence=1.5)


def test_quality_thresholds_must_be_ordered():
    with pytest.raises(ValueError):
        QualityThresholds(degraded_age_s=0.6, stale_age_s=0.2)


def test_latency_report_gives_median_and_tails():
    samples = [0.010 + 0.001 * (index % 20) for index in range(400)]
    summary = summarise_latency(samples)
    assert summary["count"] == 400
    assert summary["enough_samples"] is True
    assert summary["median_s"] <= summary["p95_s"] <= summary["p99_s"]


def test_latency_report_flags_too_few_samples():
    summary = summarise_latency([0.01, 0.02, 0.03])
    assert summary["enough_samples"] is False
    assert "200" in summary["note"]
