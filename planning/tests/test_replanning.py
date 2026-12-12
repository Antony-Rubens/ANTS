"""Section 5.3: replan policy tests."""

from planning.replanning import (
    DEFAULTS,
    TRIGGER_BLOCKED,
    TRIGGER_FAULT,
    TRIGGER_NEW_TASK,
    TRIGGER_OPERATOR,
    TRIGGER_POSE,
    decide,
    exhaustion_reason,
    policy,
    should_retry,
)


def test_policy_defaults_are_the_stated_values():
    values = policy()
    assert values == DEFAULTS


def test_quiet_rover_does_not_replan():
    decision = decide(pose_age_s=0.1, pose_quality="VALID")
    assert decision.replan is False
    assert decision.triggers == []


def test_stale_pose_triggers_a_replan_even_with_a_young_age():
    decision = decide(pose_age_s=0.2, pose_quality="STALE")
    assert decision.replan is True
    assert TRIGGER_POSE in decision.triggers


def test_pose_age_threshold_triggers_a_replan():
    assert decide(pose_age_s=1.4, pose_quality="DEGRADED").replan is False
    decision = decide(pose_age_s=1.5, pose_quality="DEGRADED")
    assert decision.replan is True
    assert TRIGGER_POSE in decision.triggers


def test_blocked_rover_triggers_a_replan():
    assert decide(blocked_ticks=39).replan is False
    decision = decide(blocked_ticks=40)
    assert decision.replan is True
    assert TRIGGER_BLOCKED in decision.triggers


def test_fault_skips_the_rate_limit():
    decision = decide(
        fault=True, since_last_replan_ticks=0, settings=DEFAULTS
    )
    assert decision.replan is True
    assert decision.triggers == [TRIGGER_FAULT]


def test_rate_limit_holds_back_other_triggers():
    decision = decide(
        new_task=True, since_last_replan_ticks=5, settings=DEFAULTS
    )
    assert decision.replan is False
    assert decision.triggers == [TRIGGER_NEW_TASK]
    assert "rate limited" in decision.reason


def test_rate_limit_passes_after_the_minimum_interval():
    decision = decide(new_task=True, since_last_replan_ticks=20)
    assert decision.replan is True


def test_operator_request_and_failed_plan_are_triggers():
    assert decide(operator_request=True).replan is True
    failed = decide(failed_plan=True)
    assert "FAILED_PLAN" in failed.triggers


def test_triggers_are_listed_together():
    decision = decide(pose_quality="STALE", blocked_ticks=50, fault=True)
    assert decision.triggers[:1] == [TRIGGER_FAULT]
    assert TRIGGER_POSE in decision.triggers
    assert TRIGGER_BLOCKED in decision.triggers


def test_retry_limit():
    assert should_retry("NO_PATH", 0) is True
    assert should_retry("NO_PATH", 1) is True
    assert should_retry("NO_PATH", 2) is False
    assert should_retry("SUCCESS", 0) is False
    assert "limit 2" in exhaustion_reason("TIMEOUT", 2)
