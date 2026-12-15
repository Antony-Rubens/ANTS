"""
Reproducible evaluation scenarios S1-S8 from the project plan.

Every scenario is a pure data description (start nodes, goals, task set) so the
same instance can be replayed across planners, maps and seeds. Scenario
geometry is written in terms of topometric node ids on the ants-arena-v1 map.
"""

from dataclasses import dataclass, field
import random

from .allocation import Task

PICKUP = "N-5-7"
DROPOFF = "N-5-9"


@dataclass(frozen=True)
class Scenario:
    scenario_id: str
    title: str
    agents: dict
    tasks: tuple = ()
    parked: dict = field(default_factory=dict)
    seed: int = 0
    expectation: str = ""
    simulation_only: bool = False

    def as_dict(self):
        return {
            "scenario_id": self.scenario_id,
            "title": self.title,
            "agents": dict(self.agents),
            "tasks": [t.as_dict() for t in self.tasks],
            "parked": dict(self.parked),
            "seed": self.seed,
            "expectation": self.expectation,
            "simulation_only": self.simulation_only,
        }


def s1_corridor_swap_with_bay():
    """Two rovers swap along the y=13 cross aisle.

    The loop through the y=9 cross aisle is the passing bay: the rover that
    loses priority detours around the loop instead of waiting for a head-on
    swap that a one-cell corridor cannot support.
    """

    return Scenario(
        scenario_id="S1",
        title="Corridor swap with passing bay",
        agents={
            "r1": {"start": "N-1-13", "goal": "N-9-13", "task_id": "T-S1-1"},
            "r2": {"start": "N-9-13", "goal": "N-1-13", "task_id": "T-S1-2"},
        },
        tasks=(
            Task("T-S1-1", "N-1-13", "N-9-13"),
            Task("T-S1-2", "N-9-13", "N-1-13"),
        ),
        expectation="Feasible with a detour through the y=9 cross aisle.",
    )


def s2_swap_without_bay():
    """Two rovers swap inside the dead-end arm x=1 above y=13.

    The arm holds only the nodes N-1-13 and N-1-16, so there is no loop and no
    bay. A head-on swap there is physically impossible.
    """

    return Scenario(
        scenario_id="S2",
        title="Opposite-direction swap without passing bay",
        agents={
            "r1": {"start": "N-1-16", "goal": "N-1-13", "task_id": "T-S2-1"},
            "r2": {"start": "N-1-13", "goal": "N-1-16", "task_id": "T-S2-2"},
        },
        tasks=(
            Task("T-S2-1", "N-1-16", "N-1-13"),
            Task("T-S2-2", "N-1-13", "N-1-16"),
        ),
        expectation="Infeasible head-on swap: expect NO_PATH or a safe hold.",
    )


def s3_intersection():
    """Three rovers cross the four-way intersection N-5-9."""

    return Scenario(
        scenario_id="S3",
        title="Four-way intersection with 3 rovers",
        agents={
            "r1": {"start": "N-5-0", "goal": "N-5-16", "task_id": "T-S3-1"},
            "r2": {"start": "N-1-9", "goal": "N-9-9", "task_id": "T-S3-2"},
            "r3": {"start": "N-5-16", "goal": "N-5-0", "task_id": "T-S3-3"},
        },
        tasks=(
            Task("T-S3-1", "N-5-0", "N-5-16"),
            Task("T-S3-2", "N-1-9", "N-9-9"),
            Task("T-S3-3", "N-5-16", "N-5-0"),
        ),
        expectation="Feasible with a time-separated crossing order.",
    )


def s4_bottleneck():
    """Six rovers share the junction N-5-13 and the corridor above it."""

    return Scenario(
        scenario_id="S4",
        title="Bottleneck with 6 rovers",
        agents={
            "r1": {"start": "N-5-0", "goal": "N-5-15", "task_id": "T-S4-1"},
            "r2": {"start": "N-5-16", "goal": "N-5-1", "task_id": "T-S4-2"},
            "r3": {"start": "N-1-13", "goal": "N-9-13", "task_id": "T-S4-3"},
            "r4": {"start": "N-9-13", "goal": "N-1-13", "task_id": "T-S4-4"},
            "r5": {"start": "N-1-9", "goal": "N-9-9", "task_id": "T-S4-5"},
            "r6": {"start": "N-9-9", "goal": "N-1-9", "task_id": "T-S4-6"},
        },
        expectation="Measure CBS branching and fallback behaviour under contention.",
    )


def s5_station_congestion():
    """Four rovers all deliver to the congested station zone N-5-7."""

    return Scenario(
        scenario_id="S5",
        title="Pickup/drop-off congestion",
        agents={
            "r1": {"start": "N-1-2", "goal": "N-5-7", "task_id": "T-S5-1"},
            "r2": {"start": "N-1-11", "goal": "N-5-7", "task_id": "T-S5-2"},
            "r3": {"start": "N-9-4", "goal": "N-5-7", "task_id": "T-S5-3"},
            "r4": {"start": "N-9-14", "goal": "N-5-7", "task_id": "T-S5-4"},
        },
        tasks=(
            Task("T-S5-1", "N-1-2", "N-5-7"),
            Task("T-S5-2", "N-1-11", "N-5-7"),
            Task("T-S5-3", "N-9-4", "N-5-7"),
            Task("T-S5-4", "N-9-14", "N-5-7"),
        ),
        expectation="Evaluate station-zone waits; the planner must not stack two rovers on the station node.",
    )


def s6_parked_obstruction():
    """A stationary rover blocks station N-1-6; the route must go around."""

    return Scenario(
        scenario_id="S6",
        title="Parked-rover obstruction",
        agents={
            "r1": {"start": "N-1-0", "goal": "N-1-13", "task_id": "T-S6-1"},
        },
        tasks=(Task("T-S6-1", "N-1-0", "N-1-13"),),
        parked={"r9": "N-1-6"},
        expectation="Reroute or wait safely; N-1-6 must stay blocked.",
    )


def s7_random_pairs(seed):
    """Random start and task pairs for statistical coverage."""

    rng = random.Random(seed)
    nodes = [
        "N-1-0", "N-1-2", "N-1-6", "N-1-11", "N-1-16",
        "N-5-0", "N-5-3", "N-5-7", "N-5-15", "N-5-16",
        "N-9-0", "N-9-4", "N-9-10", "N-9-14", "N-9-16",
    ]
    picked = rng.sample(nodes, 8)  # 4 rovers, 4 goals
    starts = picked[:4]
    goals = picked[4:]

    agents = {}
    tasks = []
    for index, (start, goal) in enumerate(zip(starts, goals), start=1):
        robot = f"r{index}"
        task_id = f"T-S7-{seed}-{index}"
        agents[robot] = {"start": start, "goal": goal, "task_id": task_id}
        tasks.append(Task(task_id, start, goal))

    return Scenario(
        scenario_id="S7",
        title=f"Random starts and task pairs (seed {seed})",
        agents=agents,
        tasks=tuple(tasks),
        seed=seed,
        expectation="Statistical coverage across seeds.",
    )


def s8_scale(robot_count):
    """Simulation-only scaling test with robot_count rovers."""

    starts = [
        "N-1-0", "N-1-16", "N-5-0", "N-5-16", "N-9-0",
        "N-9-16", "N-1-2", "N-9-14", "N-5-3", "N-5-15",
    ]
    goals = [
        "N-9-16", "N-9-0", "N-1-16", "N-1-0", "N-5-16",
        "N-5-0", "N-9-14", "N-1-2", "N-5-15", "N-5-3",
    ]

    agents = {}
    tasks = []
    for index in range(robot_count):
        robot = f"r{index + 1}"
        task_id = f"T-S8-{robot_count}-{index + 1}"
        agents[robot] = {"start": starts[index], "goal": goals[index], "task_id": task_id}
        tasks.append(Task(task_id, starts[index], goals[index]))

    return Scenario(
        scenario_id="S8",
        title=f"Scale test with {robot_count} rovers",
        agents=agents,
        tasks=tuple(tasks),
        expectation="Simulation-only scaling; report timeouts honestly.",
        simulation_only=True,
    )


def all_scenarios(seeds=(0,), scale=(3, 4, 6, 8, 10)):
    scenarios = [
        s1_corridor_swap_with_bay(),
        s2_swap_without_bay(),
        s3_intersection(),
        s4_bottleneck(),
        s5_station_congestion(),
        s6_parked_obstruction(),
    ]
    scenarios.extend(s7_random_pairs(seed) for seed in seeds)
    scenarios.extend(s8_scale(count) for count in scale)
    return scenarios
