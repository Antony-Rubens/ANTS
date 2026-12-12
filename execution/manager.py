"""Execution manager: supervisors, zones and wait-for monitoring (4.4)."""

import threading
import time

from execution.reservations import KIND_CORRIDOR, KIND_INTERSECTION, KIND_STATION, Zone
from execution.supervisor import (
    DEFAULT_MAX_SPEED_M_S,
    DEFAULT_MAX_YAW_RAD_S,
    PlanRejected,
    Supervisor,
)
from execution.waits import WaitGraph
from execution.reservations import ZoneReservations

# Demo zones on the ants-arena-v1 map. They show the three kinds the project
# plan names: a station, an intersection and a direction-locked corridor.
DEMO_ZONES = (
    Zone("station-pickup", KIND_STATION, ("N-1-2",), hold_node="N-1-0"),
    Zone("crossing-main", KIND_INTERSECTION, ("N-5-7", "N-5-9"),
         hold_node="N-5-6"),
    Zone("corridor-west", KIND_CORRIDOR, ("N-5-3", "N-5-4"),
         direction=("N-5-3", "N-5-9"), hold_node="N-5-3"),
)


class ExecutionManager:
    """One lock around rover state, zones and waits for the API and CLI."""

    def __init__(self, robot_ids=("r1", "r2", "r3"),
                 map_version="ants-arena-v1",
                 zones=DEMO_ZONES, release_frames=3, clock=None,
                 max_speed_m_s=None):
        self.clock = clock or time.monotonic
        self.lock = threading.RLock()
        ids = tuple(robot_ids)
        if len(set(ids)) != len(ids):
            raise ValueError("robot_ids must be unique")
        self.rovers = {}
        for robot_id in ids:
            if max_speed_m_s is None:
                supervisor = Supervisor(robot_id, map_version=map_version)
            else:
                supervisor = Supervisor(robot_id, map_version=map_version,
                                        max_speed_m_s=max_speed_m_s)
            self.rovers[robot_id] = supervisor
        self.map_version = map_version
        self.max_speed_m_s = (DEFAULT_MAX_SPEED_M_S if max_speed_m_s is None
                              else float(max_speed_m_s))
        self.max_yaw_rad_s = DEFAULT_MAX_YAW_RAD_S
        self.reservations = ZoneReservations(
            zones, release_frames=release_frames, clock=self.clock
        )
        self.waits = WaitGraph(clock=self.clock)

    def _supervisor(self, robot_id):
        try:
            return self.rovers[robot_id]
        except KeyError:
            raise KeyError(f"unknown robot {robot_id}") from None

    # -- inputs -----------------------------------------------------------
    def update_pose(self, pose, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            self._supervisor(pose.robot_id).update_pose(pose, now)

    def new_session(self, robot_id, session_id, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            self._supervisor(robot_id).new_session(session_id, now)

    def assign_plan(self, plan, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            robot_id = plan.get("robot_id") if isinstance(plan, dict) else None
            supervisor = self._supervisor(robot_id)
            return supervisor.set_plan(plan, now)

    # -- operator actions -------------------------------------------------
    def arm(self, robot_id, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return self._supervisor(robot_id).arm(now)

    def jog(self, robot_id, linear_m_s, angular_m_s, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return self._supervisor(robot_id).jog(linear_m_s, angular_m_s, now)

    def disarm(self, robot_id):
        with self.lock:
            return self._supervisor(robot_id).disarm()

    def hold(self, robot_id, reason="operator hold"):
        with self.lock:
            return self._supervisor(robot_id).hold(reason)

    def resume(self, robot_id, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return self._supervisor(robot_id).resume(now)

    def estop(self, robot_id=None):
        with self.lock:
            targets = ([self._supervisor(robot_id)] if robot_id is not None
                       else [self.rovers[key] for key in sorted(self.rovers)])
            for supervisor in targets:
                supervisor.estop()
                self.reservations.fault(supervisor.robot_id, "emergency stop")
            return [supervisor.robot_id for supervisor in targets]

    def reset_estop(self, robot_id=None):
        with self.lock:
            targets = ([self._supervisor(robot_id)] if robot_id is not None
                       else [self.rovers[key] for key in sorted(self.rovers)])
            for supervisor in targets:
                supervisor.reset_estop()
                self.reservations.clear_fault(supervisor.robot_id)
            return [supervisor.robot_id for supervisor in targets]

    def fault(self, robot_id, reason="rover fault"):
        with self.lock:
            state = self._supervisor(robot_id).fault(reason)
            self.reservations.fault(robot_id, reason)
            self.waits.clear(robot_id)
            return state

    def clear_fault(self, robot_id, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            state = self._supervisor(robot_id).clear_fault(now)
            self.reservations.clear_fault(robot_id)
            return state

    # -- zones and waits --------------------------------------------------
    def request_zone(self, zone_id, robot_id, direction=None, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return self.reservations.request(zone_id, robot_id, direction,
                                             now=now)

    def release_zone(self, zone_id, robot_id, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return self.reservations.release(zone_id, robot_id, now=now)

    def observe_zones(self, robot_id, footprint_nodes, valid=True):
        with self.lock:
            return self.reservations.observe(robot_id, footprint_nodes, valid)

    def wait_for(self, waiter, blocker, now=None, stationary=True):
        now = self.clock() if now is None else now
        with self.lock:
            return self.waits.wait(waiter, blocker, now=now, stationary=stationary)

    # -- output -----------------------------------------------------------
    def commands(self, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return {
                robot_id: supervisor.command(now)
                for robot_id, supervisor in sorted(self.rovers.items())
            }

    def status(self, now=None):
        now = self.clock() if now is None else now
        with self.lock:
            return {
                "map_version": self.map_version,
                "rovers": [supervisor.status()
                           for _key, supervisor in sorted(self.rovers.items())],
                "zones": self.reservations.status(),
                "waits": self.waits.status(),
                "wait_findings": self.waits.check(now),
                "safety": {
                    "estop_latched": any(
                        supervisor.state == "E_STOP_LATCHED"
                        for supervisor in self.rovers.values()
                    ),
                    "faulted": sorted(
                        supervisor.robot_id
                        for supervisor in self.rovers.values()
                        if supervisor.state == "FAULT"
                    ),
                },
            }


def demo_manager(robot_ids=("r1", "r2", "r3")):
    return ExecutionManager(robot_ids=robot_ids)


__all__ = ["ExecutionManager", "DEMO_ZONES", "PlanRejected", "demo_manager"]
