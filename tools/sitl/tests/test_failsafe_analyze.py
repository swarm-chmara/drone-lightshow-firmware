import csv
import json
import tempfile
import unittest
from pathlib import Path

from config import CONFIG, COPTER_MODE_GUIDED, COPTER_MODE_LAND
from failsafe_analyze import (analyze_run, drift, injection, kill_verdict, outcome, phase,
                              reaction, state_at, stop_time, touchdown)
from geo import LocalFrame

GUIDED, LAND = COPTER_MODE_GUIDED, COPTER_MODE_LAND
KILL = {"kill": True, "sim_fault": [], "board_fault": None}
STOP = {"kill": False, "sim_fault": [], "board_fault": "stop"}


def state(ms, mode, armed=True):
    return {"kind": "state", "vehicle_ms": ms, "mode": mode, "armed": armed}


class EventTest(unittest.TestCase):
    def test_injection_of_each_kind(self):
        observer = [{"kind": "airborne", "vehicle_ms": 50}, {"kind": "inject", "vehicle_ms": 70,
                                                             "how": "kill"}]
        self.assertEqual(injection(KILL, observer, []), (70, "kill"))
        board = [{"kind": "t0", "vehicle_ms": 10},
                 {"kind": "fault", "vehicle_ms": 90, "fault": "stop", "last_sent_ms": 85}]
        self.assertEqual(injection(STOP, observer, board), (85, "stop"))  # the last setpoint
        board[1].update(fault="runaway", last_sent_ms=None)
        self.assertEqual(injection({**STOP, "board_fault": "runaway"}, [], board),
                         (90, "runaway"))
        self.assertIsNone(injection(KILL, [], board))  # killed nothing: no inject event

    def test_reaction_is_the_first_change_after_the_injection(self):
        events = [state(10, GUIDED, False), state(20, GUIDED), state(30, LAND),
                  state(60, LAND, False)]
        self.assertEqual(reaction(events, 25), (30, "LAND"))
        self.assertEqual(reaction(events, 40), (60, "disarmed"))
        self.assertEqual(reaction([state(30, 5)], 25), (30, "5"))  # e.g. LOITER

    def test_a_land_commanded_by_the_board_is_no_reaction(self):
        events = [state(20, GUIDED), state(45, LAND), state(80, LAND, False)]
        self.assertIsNone(reaction(events, 25, board_land_ms=44))
        self.assertEqual(reaction(events, 25, board_land_ms=50), (45, "LAND"))

    def test_touchdown_after_takeoff_only(self):
        events = [{"kind": "touchdown", "vehicle_ms": 5, "speed_mps": 0.1},
                  {"kind": "touchdown", "vehicle_ms": 95, "speed_mps": 0.5}]
        self.assertEqual(touchdown(events, airborne_ms=40), (95, 0.5))
        self.assertIsNone(touchdown(events[:1], airborne_ms=40))

    def test_state_at(self):
        events = [state(10, GUIDED, False), state(20, GUIDED), state(30, LAND)]
        self.assertEqual(state_at(events, 25), (GUIDED, True))
        self.assertEqual(state_at(events, 30), (LAND, True))


class TrackTest(unittest.TestCase):
    # east 0 -> 10 m in 10 s, back to 8 m, then still: (ms, e, n, up, v_east, v_north)
    TRACK = ([(t * 1000, float(t), 0.0, 10.0, 1.0, 0.0) for t in range(11)]
             + [(11000 + t * 1000, 10.0 - t, 0.0, 10.0, -1.0, 0.0) for t in range(1, 3)]
             + [(13000 + t * 100, 8.0, 0.0, 10.0, 0.0, 0.0) for t in range(1, 30)])

    def test_drift_and_excursion(self):
        self.assertEqual(drift(self.TRACK, 0, 15000), (8.0, 10.0))

    def test_stop_needs_a_second_below_the_speed_limit(self):
        self.assertEqual(stop_time(self.TRACK, 0), 13100)
        self.assertIsNone(stop_time(self.TRACK[:-25], 0))  # only 0.4 s still

    def test_phases(self):
        traj = CONFIG.trajectory
        self.assertEqual(phase(None, traj, climbing=True), "climb")
        self.assertEqual(phase(-1.0, traj, climbing=False), "hover")
        self.assertEqual([phase(t, traj, False) for t in (1.0, 30.0, 57.0, 61.0)],
                         ["speeding up", "cruise", "slowing down", "final hold"])

    def test_outcome(self):
        self.assertEqual(outcome((9, 0.5), LAND, True, 1.0), "landed")
        self.assertEqual(outcome((9, 0.5), LAND, False, 1.0), "touched down")  # not disarmed
        self.assertEqual(outcome((9, 0.5), GUIDED, True, 1.0), "touched down")  # not in LAND
        self.assertEqual(outcome((9, 12.8), GUIDED, True, 1.0), "fell")
        self.assertEqual(outcome(None, None, False, 1.0), "no touchdown")


class VerdictTest(unittest.TestCase):
    @staticmethod
    def kills(n, landed):
        return [{"run": f"kill-{i}", "task": "a", "valid": "ok", "reaction": "LAND",
                 "outcome": "landed" if i < landed else "touched down"} for i in range(n)]

    def test_all_kills_must_land(self):
        self.assertTrue(kill_verdict(self.kills(10, 10))[0])
        ok, text = kill_verdict(self.kills(10, 9))
        self.assertFalse(ok)
        self.assertIn("9/10", text)

    def test_an_invalid_run_fails_the_verdict(self):
        rows = self.kills(2, 2) + [{"run": "gps", "task": "d", "valid": "run failed: x"}]
        ok, text = kill_verdict(rows)
        self.assertFalse(ok)
        self.assertIn("gps", text)
        self.assertTrue(kill_verdict([{"run": "gps", "task": "d", "valid": "ok"}])[0])


class RunDirectoryTest(unittest.TestCase):
    """A kill run as failsafe.py writes it: kill at 10 s, GCS failsafe at 14.5 s."""

    HOME = LocalFrame(-353632610, 1491652300)

    def write_run(self, root, heartbeat_sources):
        run = Path(root) / "kill-01"
        (run / "board").mkdir(parents=True)
        meta = {"run": "kill-01", "scenario": "kill", "task": "a", "variant": "posvel", **KILL,
                "completed": True, "error": None, "params": {},
                "heartbeat_sources": heartbeat_sources}
        (run / "meta.json").write_text(json.dumps(meta))
        events = [state(1000, GUIDED, False), state(2000, GUIDED),
                  {"kind": "airborne", "vehicle_ms": 3000},
                  {"kind": "inject", "vehicle_ms": 10000, "how": "kill"},
                  {"kind": "statustext", "vehicle_ms": 14500, "text": "FC: GCS Failsafe"},
                  state(14500, LAND), {"kind": "touchdown", "vehicle_ms": 40000, "speed_mps": 0.5},
                  state(42000, LAND, False)]
        (run / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in events))
        (run / "board" / "events.jsonl").write_text(
            json.dumps({"kind": "t0", "vehicle_ms": 1000, "t0_ms": 1500.0}) + "\n")
        with open(run / "board_heartbeats.csv", "w", newline="") as f:
            csv.writer(f).writerows([["local_s", "vehicle_ms"], [1, 8500], [2, 9500]])
        # true and EKF track: straight east at 1 m/s from t = 3 s, stopping at 13 s
        truth, ekf = [["local_s", "vehicle_ms", "lat_e7", "lon_e7", "alt_m", "vn", "ve", "vd"]], \
            [["local_s", "time_boot_ms", "lat_e7", "lon_e7", "relative_alt_mm"]]
        for ms in range(0, 45000, 500):
            east = min(max(ms - 3000, 0), 10000) / 1000
            lat, lon = self.HOME.to_latlon_e7(east, 0.0)
            truth.append([0, ms, lat, lon, 594.0, 0.0, 1.0 if 3000 < ms < 13000 else 0.0, 0.0])
            ekf.append([0, ms, lat, lon, 10000])
        for name, rows in (("truth.csv", truth), ("positions.csv", ekf)):
            with open(run / name, "w", newline="") as f:
                csv.writer(f).writerows(rows)
        return run

    def test_kill_run_row(self):
        with tempfile.TemporaryDirectory() as root:
            row, marks = analyze_run(self.write_run(root, {"1/1": 900, "245/191": 60}),
                                     CONFIG)
        self.assertEqual(row["valid"], "ok")
        self.assertEqual((row["reaction"], row["reaction_s"], row["since_heartbeat_s"]),
                         ("LAND", "4.50", "5.00"))
        self.assertEqual((row["inject_t_s"], row["phase"]), ("8.5", "cruise"))
        self.assertEqual((row["touchdown_s"], row["drift_m"], row["outcome"]),
                         ("30.00", "3.00", "landed"))
        self.assertEqual(row["reaction_drift_m"], "0.00")  # stopped before the failsafe
        self.assertEqual(row["fc_messages"], "GCS Failsafe")
        self.assertEqual((marks["inject_ms"], marks["react_ms"], marks["touch_ms"]),
                         (10000, 14500, 40000))

    def test_a_foreign_heartbeat_invalidates_the_run(self):
        with tempfile.TemporaryDirectory() as root:
            row, _ = analyze_run(self.write_run(root, {"1/1": 900, "255/190": 3}), CONFIG)
        self.assertIn("255/190", row["valid"])


if __name__ == "__main__":
    unittest.main()
