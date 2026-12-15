"""
Replan policy.

The planner makes plans. This module decides *when* to ask it again, and how
many attempts are allowed. Team A must confirm the numbers (input A-5.3-3);
until then the values come from ``config/team_b_settings.json`` and are the
stated defaults listed below.

Rules:

1. A stale pose is the strongest trigger: the plan no longer starts from a
   known position.
2. A rover blocked for ``blocked_ticks_replan`` ticks gets a replan.
3. A fault, a new task and an operator command always replan.
4. Two replans are never closer than ``min_replan_interval_ticks`` ticks,
   except for a fault, which is always allowed.
5. A failed plan is retried at most ``max_retries`` times for the same task.
   After that the task is failed, not retried forever.

The functions are pure: no clock, no I/O, so the dashboard and the execution
manager can call them with their own counters.
"""

from dataclasses import dataclass, field

from .settings import load_settings

STALE_POSE = "STALE"
INVALID_POSE = "INVALID"

TRIGGER_POSE = "POSE_STALE"
TRIGGER_BLOCKED = "BLOCKED"
TRIGGER_FAULT = "FAULT"
TRIGGER_NEW_TASK = "NEW_TASK"
TRIGGER_OPERATOR = "OPERATOR"
TRIGGER_FAILED_PLAN = "FAILED_PLAN"

REPLAN_TRIGGERS = (
    TRIGGER_POSE,
    TRIGGER_BLOCKED,
    TRIGGER_FAULT,
    TRIGGER_NEW_TASK,
    TRIGGER_OPERATOR,
    TRIGGER_FAILED_PLAN,
)

# Stated defaults, pending Team A (A-5.3-3). The settings file is authoritative.
DEFAULTS = {
    "pose_age_replan_s": 1.5,
    "blocked_ticks_replan": 40,
    "min_replan_interval_ticks": 20,
    "max_retries": 2,
}


@dataclass
class ReplanDecision:
    replan: bool
    triggers: list = field(default_factory=list)
    reason: str = ""

    def as_dict(self):
        return {
            "replan": self.replan,
            "triggers": list(self.triggers),
            "reason": self.reason,
        }


def policy(settings=None):
    """Return the replan policy values, with defaults for a missing file."""

    if settings is None:
        try:
            settings = load_settings()["replanning"]
        except Exception:
            settings = dict(DEFAULTS)
    merged = dict(DEFAULTS)
    merged.update(
        {
            key: settings[key]
            for key in DEFAULTS
            if key in settings
        }
    )
    return merged


def decide(
    pose_age_s=0.0,
    pose_quality="VALID",
    blocked_ticks=0,
    fault=False,
    new_task=False,
    operator_request=False,
    failed_plan=False,
    since_last_replan_ticks=None,
    settings=None,
):
    """Return a ReplanDecision for one rover.

    ``since_last_replan_ticks`` is None when the rover has never been replanned.
    """

    values = policy(settings)
    triggers = []

    if fault:
        triggers.append(TRIGGER_FAULT)
    if pose_quality in (STALE_POSE, INVALID_POSE):
        triggers.append(TRIGGER_POSE)
    elif pose_age_s >= values["pose_age_replan_s"]:
        triggers.append(TRIGGER_POSE)
    if blocked_ticks >= values["blocked_ticks_replan"]:
        triggers.append(TRIGGER_BLOCKED)
    if new_task:
        triggers.append(TRIGGER_NEW_TASK)
    if operator_request:
        triggers.append(TRIGGER_OPERATOR)
    if failed_plan:
        triggers.append(TRIGGER_FAILED_PLAN)

    if not triggers:
        return ReplanDecision(False, reason="no trigger")

    # A fault skips the rate limit: safety first.
    if TRIGGER_FAULT not in triggers and since_last_replan_ticks is not None:
        if since_last_replan_ticks < values["min_replan_interval_ticks"]:
            return ReplanDecision(
                False,
                triggers=triggers,
                reason=(
                    "rate limited: "
                    f"{since_last_replan_ticks} ticks < "
                    f"{values['min_replan_interval_ticks']} ticks"
                ),
            )

    return ReplanDecision(True, triggers=triggers, reason=", ".join(triggers))


def should_retry(status, retries, settings=None):
    """True when a failed plan may be tried again for the same task."""

    if status == "SUCCESS":
        return False
    return int(retries) < policy(settings)["max_retries"]


def exhaustion_reason(status, retries, settings=None):
    """Short text for the task log when retries are used up."""

    values = policy(settings)
    return (
        f"{status} after {retries} retr{'y' if retries == 1 else 'ies'}"
        f" (limit {values['max_retries']})"
    )
