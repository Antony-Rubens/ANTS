"""Wait-for graph monitoring (section 4.4).

A cycle, or a long wait behind a stationary blocker, suggests a real problem.
A timeout alone is not proof of a deadlock, so a long wait with a moving
blocker only recommends that the supervisor keeps waiting.
"""

import time


class WaitGraph:
    def __init__(self, clock=None):
        self.clock = clock or time.monotonic
        self._waits = {}

    def wait(self, waiter, blocker, now=None, stationary=True):
        if waiter == blocker:
            raise ValueError("a rover cannot wait for itself")
        now = self.clock() if now is None else now
        existing = self._waits.get(waiter)
        if existing is None or existing["blocker"] != blocker:
            self._waits[waiter] = {
                "waiter": waiter,
                "blocker": blocker,
                "since": now,
                "stationary": bool(stationary),
            }
        else:
            existing["stationary"] = bool(stationary)
        return self._waits[waiter]

    def clear(self, waiter):
        self._waits.pop(waiter, None)

    def waiters(self):
        return sorted(self._waits)

    def _cycle_from(self, start):
        path = [start]
        seen = {start}
        current = self._waits[start]["blocker"]
        while current in self._waits:
            if current == start:
                return path
            if current in seen:
                return []
            path.append(current)
            seen.add(current)
            current = self._waits[current]["blocker"]
        return []

    def cycles(self):
        found = []
        seen = set()
        for waiter in sorted(self._waits):
            cycle = self._cycle_from(waiter)
            if cycle:
                key = frozenset(cycle)
                if key not in seen:
                    seen.add(key)
                    found.append(cycle)
        return found

    def check(self, now=None, wait_threshold_s=2.0):
        """Return findings with a recommended action for each waiter."""

        now = self.clock() if now is None else now
        if wait_threshold_s <= 0:
            raise ValueError("wait_threshold_s must be greater than zero")

        findings = []
        cyclic = set()
        for cycle in self.cycles():
            cyclic.update(cycle)
            findings.append({
                "kind": "cycle",
                "robots": list(cycle),
                "action": "hold, investigate and replan",
                "reason": "wait-for cycle",
            })

        for waiter in sorted(self._waits):
            if waiter in cyclic:
                continue
            entry = self._waits[waiter]
            waited = now - entry["since"]
            if waited < wait_threshold_s:
                continue
            if entry["stationary"]:
                findings.append({
                    "kind": "prolonged_wait",
                    "robots": [waiter, entry["blocker"]],
                    "waited_s": round(waited, 3),
                    "action": "hold and replan",
                    "reason": "long wait behind a stationary blocker",
                })
            else:
                findings.append({
                    "kind": "prolonged_wait",
                    "robots": [waiter, entry["blocker"]],
                    "waited_s": round(waited, 3),
                    "action": "keep waiting",
                    "reason": "blocker is still moving; a timeout alone is not deadlock",
                })
        return findings

    def status(self):
        return [
            dict(entry) for entry in
            (self._waits[key] for key in sorted(self._waits))
        ]
