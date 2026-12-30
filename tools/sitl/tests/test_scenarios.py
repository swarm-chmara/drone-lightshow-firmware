import math
import unittest

from config import CONFIG, CONTROLLER_PARM, SITL_OVERRIDES_PARM
from parm import merge, read_parm
from scenarios import SCENARIOS, kill_delays, plan_runs
from trajectory import Runaway

FS = CONFIG.failsafe


class KillPlanTest(unittest.TestCase):
    def test_one_random_moment_in_each_part_of_the_window(self):
        delays = kill_delays(seed=7, count=10, window_s=70.0)
        self.assertEqual(len(delays), 10)
        for i, d in enumerate(delays):
            self.assertGreaterEqual(d, 7.0 * i)
            self.assertLess(d, 7.0 * (i + 1))

    def test_repeatable_with_the_same_seed_only(self):
        self.assertEqual(kill_delays(7, 10, 70.0), kill_delays(7, 10, 70.0))
        self.assertNotEqual(kill_delays(7, 10, 70.0), kill_delays(8, 10, 70.0))

    def test_plan_has_one_run_per_kill_and_per_other_scenario(self):
        runs = plan_runs(["kill", "battery"], kills=3, seed=1, kill_window_s=70.0)
        self.assertEqual([r[0] for r in runs], ["kill-01", "kill-02", "kill-03", "battery"])
        self.assertTrue(all(r[1] == "kill" and r[2] is not None for r in runs[:3]))
        self.assertEqual(runs[-1], ("battery", "battery", None))


class ScenarioTableTest(unittest.TestCase):
    def test_every_item_of_the_task_is_covered(self):
        self.assertEqual(sorted({s.task for s in SCENARIOS.values()}), list("abcdef"))
        # b) in both variants of stage 1, as the task asks
        self.assertEqual({s.variant for s in SCENARIOS.values() if s.task == "b"},
                         {"pos", "posvel"})

    def test_battery_drop_triggers_low_but_not_critical_in_sitl(self):
        p = merge(read_parm(CONTROLLER_PARM), read_parm(SITL_OVERRIDES_PARM))
        self.assertLess(p["BATT_CRT_VOLT"], FS.battery_low_v)
        self.assertLess(FS.battery_low_v, p["BATT_LOW_VOLT"])

    def test_runaway_targets_reach_the_sitl_fence_early_in_the_window(self):
        radius = merge(read_parm(CONTROLLER_PARM), read_parm(SITL_OVERRIDES_PARM))["FENCE_RADIUS"]
        traj = CONFIG.trajectory
        run = Runaway(traj.sample(FS.fault_at_s), FS.fault_at_s)
        dt = next(k * 0.1 for k in range(1000)
                  if math.hypot(*run.sample(FS.fault_at_s + k * 0.1).pos[:2]) >= radius)
        # leaves time for GUID_TIMEOUT (3 s) and the reaction within the watch
        self.assertLess(dt + 3.0 + 5.0, FS.observe_s)


if __name__ == "__main__":
    unittest.main()
