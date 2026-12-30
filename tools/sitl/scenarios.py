"""Stage 2 scenarios and the plan of runs. Pure data and math, no I/O.

Letters are the items of the stage 2 task. The board plays its own faults
(board.py --fault); the observer in failsafe.py kills the board or changes
SITL parameters in flight.
"""

import random
from dataclasses import dataclass

from config import CONFIG


@dataclass(frozen=True)
class Scenario:
    task: str  # letter of the stage 2 task
    variant: str  # the board's setpoints: pos or posvel
    board_fault: str | None = None  # played by board.py: stop, runaway or disarm
    sim_fault: tuple = ()  # (name, value): SITL parameters the observer changes in flight
    kill: bool = False  # the observer kills board.py
    run_params: tuple = ()  # (name, value): set before takeoff, for this run only


SCENARIOS = {
    "kill": Scenario("a", "posvel", kill=True),
    "stop-pos": Scenario("b", "pos", board_fault="stop"),
    "stop-posvel": Scenario("b", "posvel", board_fault="stop"),
    # extra (accepted 2026-12-30): the same with a shorter GUIDED timeout, for stage 6
    "stop-posvel-gt1": Scenario("b", "posvel", board_fault="stop",
                                run_params=(("GUID_TIMEOUT", 1.0),)),
    "battery": Scenario("c", "posvel",
                        sim_fault=(("SIM_BATT_VOLTAGE", CONFIG.failsafe.battery_low_v),)),
    "gps": Scenario("d", "posvel", sim_fault=(("SIM_GPS1_ENABLE", 0.0),)),
    "fence-pos": Scenario("e", "pos", board_fault="runaway"),
    "fence-posvel": Scenario("e", "posvel", board_fault="runaway"),
    "disarm": Scenario("f", "posvel", board_fault="disarm"),
}


def kill_delays(seed, count, window_s):
    """One random moment in each of `count` equal parts of [0, window_s), in order.

    Every part of the flight gets a kill (climb, hover, trajectory), while the
    moments stay random and repeatable with the seed.
    """
    rng = random.Random(seed)
    part = window_s / count
    return [(i + rng.random()) * part for i in range(count)]


def plan_runs(names, kills, seed, kill_window_s):
    """[(run name, scenario name, kill delay after airborne [s] or None)]."""
    runs = []
    for name in names:
        if SCENARIOS[name].kill:
            delays = kill_delays(seed, kills, kill_window_s)
            runs += [(f"{name}-{i + 1:02d}", name, round(d, 3)) for i, d in enumerate(delays)]
        else:
            runs.append((name, name, None))
    return runs
