"""Wait-for graph tests for section 4.4."""

import pytest

from execution.waits import WaitGraph


class FakeClock:
    def __init__(self, now=0.0):
        self.now = now

    def __call__(self):
        return self.now


def test_cycle_is_reported_with_a_replan_action():
    waits = WaitGraph()
    waits.wait("r1", "r2", now=0.0)
    waits.wait("r2", "r1", now=0.1)
    findings = waits.check(now=0.1, wait_threshold_s=1.0)
    assert waits.cycles() == [["r1", "r2"]]
    assert findings[0]["kind"] == "cycle"
    assert "replan" in findings[0]["action"]


def test_long_wait_behind_a_stationary_blocker_asks_for_a_replan():
    clock = FakeClock()
    waits = WaitGraph(clock=clock)
    waits.wait("r1", "r2", now=0.0, stationary=True)
    clock.now = 2.5
    findings = waits.check()
    assert findings[0]["kind"] == "prolonged_wait"
    assert findings[0]["action"] == "hold and replan"


def test_timeout_alone_is_not_a_deadlock():
    clock = FakeClock()
    waits = WaitGraph(clock=clock)
    waits.wait("r1", "r2", now=0.0, stationary=False)
    clock.now = 9.0
    findings = waits.check()
    assert findings[0]["action"] == "keep waiting"


def test_short_wait_is_not_reported():
    waits = WaitGraph()
    waits.wait("r1", "r2", now=0.0)
    assert waits.check(now=1.0, wait_threshold_s=2.0) == []


def test_short_cycle_does_not_swallow_the_longer_one():
    waits = WaitGraph()
    waits.wait("r1", "r2", now=0.0)
    waits.wait("r2", "r3", now=0.0)
    waits.wait("r3", "r1", now=0.0)
    assert waits.cycles() == [["r1", "r2", "r3"]]


def test_clear_removes_the_wait():
    waits = WaitGraph()
    waits.wait("r1", "r2", now=0.0)
    waits.clear("r1")
    assert waits.waiters() == []
    assert waits.cycles() == []


def test_a_rover_cannot_wait_for_itself():
    with pytest.raises(ValueError):
        WaitGraph().wait("r1", "r1")
