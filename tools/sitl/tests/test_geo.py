import unittest

from geo import LATLON_TO_M, LocalFrame

CMAC = LocalFrame(-353632610, 1491652300)  # SITL home used by run.sh


class LocalFrameTest(unittest.TestCase):
    def test_scaling_matches_ardupilot_constant(self):
        # LOCATION_SCALING_FACTOR literal from older AP_Common/Location.h
        self.assertAlmostEqual(LATLON_TO_M, 0.011131884502145034, places=17)

    def test_origin_maps_to_origin(self):
        self.assertEqual(CMAC.to_latlon_e7(0.0, 0.0), (-353632610, 1491652300))
        self.assertEqual(CMAC.to_en(-353632610, 1491652300), (0.0, 0.0))

    def test_north_offset(self):
        lat, lon = CMAC.to_latlon_e7(0.0, 100.0)
        self.assertEqual(lat - CMAC.lat0_e7, round(100.0 / LATLON_TO_M))  # 8983
        self.assertEqual(lon, CMAC.lon0_e7)

    def test_east_offset_scales_with_latitude(self):
        frame = LocalFrame(600000000, 0)  # 60 deg N: cos = 0.5
        lat, lon = frame.to_latlon_e7(100.0, 0.0)
        self.assertEqual(lat, frame.lat0_e7)
        self.assertEqual(lon, round(2 * 100.0 / LATLON_TO_M))  # 17966

    def test_round_trip_within_rounding(self):
        for frame in (CMAC, LocalFrame(511000000, 170300000)):  # also Wroclaw
            for e in range(-50, 51, 5):
                for n in range(-50, 51, 5):
                    e2, n2 = frame.to_en(*frame.to_latlon_e7(e + 0.123, n - 0.456))
                    self.assertLess(abs(e2 - (e + 0.123)), 0.006)
                    self.assertLess(abs(n2 - (n - 0.456)), 0.006)


if __name__ == "__main__":
    unittest.main()
