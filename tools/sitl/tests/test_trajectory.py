import math
import unittest

from trajectory import CircleTrajectory

TRAJ = CircleTrajectory()
TIMES = [i * 0.01 for i in range(6001)]  # 0..60 s, every 10 ms


def norm(*xs):
    return math.sqrt(sum(x * x for x in xs))


class CircleTrajectoryTest(unittest.TestCase):
    def test_starts_at_hover_point_at_rest(self):
        st = TRAJ.sample(0.0)
        self.assertEqual(st.pos, (0.0, 0.0, 10.0))
        self.assertEqual(norm(*st.vel), 0.0)
        self.assertEqual(norm(*st.acc), 0.0)

    def test_ends_at_rest(self):
        st = TRAJ.sample(60.0)
        self.assertEqual(norm(*st.vel), 0.0)
        self.assertAlmostEqual(norm(*st.acc), 0.0, places=12)

    def test_holds_before_start_and_after_end(self):
        self.assertEqual(TRAJ.sample(-5.0), TRAJ.sample(0.0))
        self.assertEqual(TRAJ.sample(65.0), TRAJ.sample(60.0))

    def test_stays_on_circle_within_altitude_band(self):
        for t in TIMES:
            e, n, u = TRAJ.sample(t).pos
            self.assertAlmostEqual(norm(e - 10.0, n), 10.0, places=9)
            self.assertGreaterEqual(u, 8.0 - 1e-12)
            self.assertLessEqual(u, 12.0 + 1e-12)

    def test_cruise_speed_is_3_mps(self):
        for t in TIMES:
            if 5.0 <= t <= 55.0:
                v = TRAJ.sample(t).vel
                self.assertAlmostEqual(norm(v.e, v.n), 3.0, places=9)

    def test_altitude_spans_plus_minus_2_m(self):
        alts = [TRAJ.sample(t).pos.u for t in TIMES]
        self.assertAlmostEqual(max(alts), 12.0, places=3)
        self.assertAlmostEqual(min(alts), 8.0, places=3)

    def test_velocity_is_derivative_of_position(self):
        h = 1e-5
        for t in TIMES[1:-1]:
            p1, p0 = TRAJ.sample(t + h).pos, TRAJ.sample(t - h).pos
            v = TRAJ.sample(t).vel
            for a, b, c in zip(p1, p0, v, strict=True):
                self.assertAlmostEqual((a - b) / (2 * h), c, places=5)

    def test_acceleration_is_derivative_of_velocity(self):
        h = 1e-5
        for t in TIMES[1:-1]:
            v1, v0 = TRAJ.sample(t + h).vel, TRAJ.sample(t - h).vel
            acc = TRAJ.sample(t).acc
            for a, b, c in zip(v1, v0, acc, strict=True):
                self.assertAlmostEqual((a - b) / (2 * h), c, places=5)

    def test_acceleration_continuous_at_ramp_edges(self):
        for edge in (5.0, 55.0):
            a0, a1 = TRAJ.sample(edge - 1e-7).acc, TRAJ.sample(edge + 1e-7).acc
            self.assertLess(norm(*(x - y for x, y in zip(a0, a1, strict=True))), 1e-5)

    def test_acceleration_is_gentle(self):
        peak = max(norm(*TRAJ.sample(t).acc) for t in TIMES)
        # 1.17 m/s^2 at t = 2.6 s: tangential 1.125 at half speed, plus the
        # centripetal (0.23) and vertical (0.22) parts
        self.assertLess(peak, 1.2)

    def test_setpoints_every_100_ms_including_end(self):
        times = TRAJ.setpoint_times(0.1)
        self.assertEqual(len(times), 601)
        self.assertEqual(times[0], 0.0)
        self.assertAlmostEqual(times[-1], 60.0, places=9)

    def test_rejects_inconsistent_parameters(self):
        with self.assertRaises(ValueError):
            CircleTrajectory(duration_s=8.0, ramp_s=5.0)
        with self.assertRaises(ValueError):
            CircleTrajectory(radius_m=0.0)
        with self.assertRaises(ValueError):
            TRAJ.setpoint_times(0.07)


if __name__ == "__main__":
    unittest.main()
