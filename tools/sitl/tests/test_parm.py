import math
import unittest

from config import CONFIG, CONTROLLER_PARM, PACK_CELLS, SITL_OVERRIDES_PARM, SITL_PACK_CELLS
from parm import MAX_LINE, ParmError, check_params, merge, parse_parm, read_parm


class ParseTest(unittest.TestCase):
    def test_separators_comments_and_order(self):
        text = "# header\n\nFS_GCS_ENABLE 5\nFS_GCS_TIMEOUT\t5.5\nFENCE_RADIUS,30\n"
        params = parse_parm(text)
        self.assertEqual(params, {"FS_GCS_ENABLE": 5.0, "FS_GCS_TIMEOUT": 5.5,
                                  "FENCE_RADIUS": 30.0})
        self.assertEqual(list(params), ["FS_GCS_ENABLE", "FS_GCS_TIMEOUT", "FENCE_RADIUS"])

    def test_rejects_lines_that_some_loader_reads_differently(self):
        bad = {
            "FS_GCS_ENABLE 5 # Land\n": "NAME VALUE",  # other loaders unchecked
            "FS_GCS_ENABLE=5\n": "NAME VALUE",
            "  # indented\n": "first column",  # ArduPilot: a parameter named '#'
            "fs_gcs_enable 5\n": "bad parameter name",  # names are matched exactly
            "NAME_LONGER_THAN_16 1\n": "bad parameter name",  # AP_MAX_NAME_SIZE
            "FS_GCS_ENABLE five\n": "bad value",
            "FS_GCS_ENABLE nan\n": "bad value",
            "FS_GCS_ENABLE 5\nFS_GCS_ENABLE 1\n": "set twice",
            "# " + "x" * MAX_LINE + "\n": "longer than",  # ArduPilot would split it
        }
        for text, message in bad.items():
            with self.subTest(text=text), self.assertRaisesRegex(ParmError, message):
                parse_parm(text)

    def test_error_names_file_and_line(self):
        with self.assertRaisesRegex(ParmError, r"^f\.parm:3: "):
            parse_parm("# a\nFS_GCS_ENABLE 5\nFENCE_RADIUS\n", "f.parm")

    def test_later_layers_win(self):
        self.assertEqual(merge({"A": 1.0, "B": 2.0}, {"B": 3.0}), {"A": 1.0, "B": 3.0})

    def test_check_reports_unknown_and_different_values_only(self):
        vehicle = {"BATT_CRT_VOLT": 13.199999809265137, "FENCE_RADIUS": 150.0}  # float32
        problems = check_params({"BATT_CRT_VOLT": 13.2, "FENCE_RADIUS": 30.0, "TYPO": 1.0},
                                vehicle.get)
        self.assertEqual(problems, ["FENCE_RADIUS is 150, expected 30",
                                    "TYPO: no answer (unknown parameter?)"])


class ProjectFilesTest(unittest.TestCase):
    """The controller file and the SITL overrides, as committed."""

    @classmethod
    def setUpClass(cls):
        cls.controller = read_parm(CONTROLLER_PARM)
        cls.overrides = read_parm(SITL_OVERRIDES_PARM)

    def test_gcs_failsafe_lands_when_our_board_goes_silent(self):
        self.assertEqual(self.controller["FS_GCS_ENABLE"], 5)  # Land
        self.assertEqual(self.controller["FS_GCS_TIMEOUT"], 5)
        self.assertEqual(self.controller["MAV_GCS_SYSID"], CONFIG.flight.sysid)

    def test_overrides_only_change_controller_or_simulator_parameters(self):
        # a misspelt name would add a parameter instead of overriding one
        for name in self.overrides:
            self.assertTrue(name in self.controller or name.startswith("SIM_"), name)

    def test_battery_thresholds_are_the_same_per_cell(self):
        for name in ("BATT_LOW_VOLT", "BATT_CRT_VOLT"):
            self.assertAlmostEqual(self.controller[name] / PACK_CELLS,
                                   self.overrides[name] / SITL_PACK_CELLS, places=6, msg=name)

    def test_sitl_fence_leaves_room_for_the_stage_1_trajectory(self):
        p = merge(self.controller, self.overrides)
        traj = CONFIG.trajectory
        points = [traj.sample(k * 0.1).pos for k in range(round(traj.duration_s / 0.1) + 1)]
        reach = max(math.hypot(q.e, q.n) for q in points)  # from home, the takeoff point
        self.assertLess(reach + p["FENCE_MARGIN"], p["FENCE_RADIUS"])
        self.assertLess(max(q.u for q in points) + p["FENCE_MARGIN"], p["FENCE_ALT_MAX"])


if __name__ == "__main__":
    unittest.main()
