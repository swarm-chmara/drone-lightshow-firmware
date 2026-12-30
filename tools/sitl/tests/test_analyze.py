import unittest
from dataclasses import asdict

from analyze import compute_errors, lag_and_path, percentile, summarize
from config import Acceptance
from geo import LocalFrame
from trajectory import CircleTrajectory

TRAJ = CircleTrajectory()
HOME = (-353632610, 1491652300)
T0_MS = 20000.5  # setpoint clock is fractional, time_boot_ms is not


def meta(completed=True):
    return {"variant": "test", "type_mask": 0, "completed": completed, "t0_ms": T0_MS,
            "trajectory": asdict(TRAJ), "flight": {"hold_s": 3.0},
            "home": {"lat_e7": HOME[0], "lon_e7": HOME[1]}}


def flight(offset=(0.0, 0.0, 0.0), delay_s=0.0, start_ms=15000, end_ms=90000):
    """GLOBAL_POSITION_INT rows every 20 ms: the reference, shifted and delayed."""
    frame = LocalFrame(*HOME)
    rows = []
    for ms in range(start_ms, end_ms, 20):
        p = TRAJ.sample((ms - T0_MS) / 1000.0 - delay_s).pos
        lat, lon = frame.to_latlon_e7(p.e + offset[0], p.n + offset[1])
        rows.append({"time_boot_ms": str(ms), "lat_e7": str(lat), "lon_e7": str(lon),
                     "relative_alt_mm": str(round((p.u + offset[2]) * 1000))})
    return rows


class AnalyzeTest(unittest.TestCase):
    def test_perfect_tracking_has_only_rounding_error(self):
        rows = compute_errors(meta(), flight())
        self.assertLess(max(r.err for r in rows), 0.01)  # 1e-7 deg and 1 mm rounding

    def test_window_is_trajectory_plus_hold_in_vehicle_time(self):
        rows = compute_errors(meta(), flight())
        self.assertGreaterEqual(rows[0].t, 0.0)
        self.assertLess(rows[0].t, 0.02)
        self.assertLessEqual(rows[-1].t, 63.0)
        self.assertGreater(rows[-1].t, 62.98)
        self.assertEqual(len(rows), 3150)  # 63 s at 50 Hz

    def test_constant_offset_gives_constant_error(self):
        rows = compute_errors(meta(), flight(offset=(0.3, 0.0, -0.4)))
        for r in rows:
            self.assertAlmostEqual(r.err, 0.5, delta=0.01)
            self.assertAlmostEqual(r.err_h, 0.3, delta=0.01)
            self.assertAlmostEqual(r.err_v, -0.4, delta=0.002)

    def test_delay_is_found_and_shape_error_stays_small(self):
        rows = compute_errors(meta(), flight(delay_s=1.0))
        lag_s, path_m = lag_and_path(TRAJ, rows)
        self.assertAlmostEqual(lag_s, 1.0, delta=0.011)
        self.assertLess(path_m, 0.03)  # tabulation step 10 ms at 3 m/s
        self.assertGreater(max(r.err for r in rows), 2.9)  # ~3 m/s * 1 s at the same time

    def test_offset_without_delay_shows_as_path_error(self):
        rows = compute_errors(meta(), flight(offset=(0.0, 0.0, 0.5)))
        lag_s, path_m = lag_and_path(TRAJ, rows)
        self.assertAlmostEqual(lag_s, 0.0, delta=0.011)
        self.assertAlmostEqual(path_m, 0.5, delta=0.01)

    def test_percentile_nearest_rank(self):
        values = list(range(1, 101))
        self.assertEqual(percentile(values, 95), 95)
        self.assertEqual(percentile(values, 100), 100)
        self.assertEqual(percentile([7.0], 95), 7.0)

    def test_pass_needs_completed_flight_below_criterion(self):
        sp = [{"sent_ms": "100.5", "due_ms": "100.0"}]
        rows = compute_errors(meta(), flight(offset=(0.0, 0.9, 0.0)))
        self.assertTrue(summarize(meta(), rows, sp, Acceptance(max_error_m=1.0))["pass"])
        self.assertFalse(summarize(meta(), rows, sp, Acceptance(max_error_m=0.8))["pass"])
        self.assertFalse(summarize(meta(completed=False), rows, sp, Acceptance())["pass"])
        s = summarize(meta(), rows, sp, Acceptance())
        self.assertEqual(s["max_late_ms"], 0.5)
        self.assertEqual(s["max_gap_ms"], 20)

    def test_missing_samples_fail_even_with_small_error(self):
        sp = [{"sent_ms": "100.0", "due_ms": "100.0"}]
        ok = flight()
        gap = [p for p in ok if not 50000 <= int(p["time_boot_ms"]) < 50200]  # 200 ms hole
        early = flight(end_ms=70000)  # stream stops 13 s before the end of the window
        for positions, gap_ms in ((gap, 220), (early, 13020)):  # 63 s - 49.98 s
            s = summarize(meta(), compute_errors(meta(), positions), sp, Acceptance())
            self.assertFalse(s["pass"])
            self.assertAlmostEqual(s["max_gap_ms"], gap_ms, delta=1)
        self.assertFalse(summarize(meta(), [], sp, Acceptance())["pass"])


if __name__ == "__main__":
    unittest.main()
