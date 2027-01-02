import unittest
from dataclasses import replace

from electrical import HZ, LIMIT
from headroom import Bound, envelope, mode_caps, ranking, screen, summary
from operating import Air, Curve, best
from winding import Motor, under_limit


class FirstLimit(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.c = Curve(
            [
                Air(
                    n * 1000,
                    4 * n / 54,
                    3530 * (n / 54) ** 2,
                    0.603 * (n / 54) ** 1.8,
                    1.8 * (n / 54) ** 2,
                )
                for n in (18, 28, 32, 43, 50, 54, 60, 67, 73)
            ],
            0.9,
        )

    def test_both_screens_are_paired_by_geometry(self):
        base = {"A": 55000, "B": 50500}
        fine = {"B": 52000, "A": 54000}
        self.assertNotIn("br07_10_both", mode_caps(base))
        out = mode_caps(base, fine)
        self.assertEqual(out["br07_10"], base)
        self.assertEqual(out["br07_10_both"], {"A": 54000, "B": 50500})
        self.assertIsNone(out["electrical"]["A"])
        self.assertEqual(out["fixed50k"]["B"], 50000)
        for invalid in ({"C": 56000, "A": 50000}, {"A": 53000, "B": None}):
            with self.assertRaises(ValueError):
                mode_caps(base, invalid)

    def test_cross_check_smooth_curve(self):
        for f in (HZ[0], 50000, 100000):
            for m in (self.m, replace(self.m, bus_V=10.5, resistance=4.1)):
                b = envelope(m, f)(self.c)
                d = best(self.c, m, f, LIMIT, bins=400)
                self.assertLessEqual(b.low, d["rpm"])
                self.assertGreaterEqual(b.high, d["rpm"])
                self.assertLessEqual(b.high - b.low, 0.10001)
                self.assertEqual(b.reason, d["active"])

    def test_narrow_forbidden_speed_band(self):
        # An abrupt but monotone load increase crosses the available torque.
        # A uniform 100-bin scan steps over the first forbidden band.
        f = HZ[0]
        n = 38420
        m = self.m
        t = (under_limit(m, f, n, LIMIT).mean_A - m.drag_A) * m.k
        curve = Curve(
            [
                Air(s, s / 10000, (s / 1000) ** 2, load, s / 60000)
                for s, load in (
                    (18000, 0.15),
                    (n - 10, 0.27),
                    (n, t + 0.00002),
                    (n + 50, t + 0.00003),
                    (60000, t + 0.10),
                    (73000, t + 0.64),
                )
            ],
            0.9,
        )
        b = envelope(m, f)(curve, tol_rpm=0.001)
        self.assertGreater(b.low, n - 10)
        self.assertLessEqual(b.high, n + 0.001)
        self.assertGreater(best(curve, m, f, LIMIT)["rpm"], n + 50)
        self.assertEqual(b.reason, "rms")

    def test_cap_and_missing_floor(self):
        b = Bound(45000, 45000.1, "rms")
        a, z, pa, pz, mode = screen(self.c, b, 40000)
        self.assertEqual((a, z, mode), (40000, 40000, "cap"))
        self.assertEqual(pa, pz)
        self.assertEqual(pa, self.c(40000).pa)
        self.assertIsNone(screen(self.c, b, 28000, 32000)[2])
        self.assertEqual(screen(self.c, b, 15000)[4], "below")

    def test_zero_and_map_limits(self):
        self.assertEqual(envelope(self.m, 1000, 0.01)(self.c).reason, "stall")
        b = envelope(replace(self.m, bus_V=17.0), 200000, 1.3)(self.c)
        self.assertEqual(b, Bound(73000, 73000, "map"))
        with self.assertRaises(ValueError):
            envelope(self.m, 0)
        with self.assertRaises(ValueError):
            envelope(self.m, 999)(self.c, -1)

    def test_common_requires_full_coverage(self):
        a = {"case": 1, "pa": 3500, "upper_pa": 3500.02, "reason": "rms"}
        b = {"case": 2, "pa": None, "upper_pa": None, "reason": "below"}
        rows = ranking([a, {**a, "pa": 4000, "upper_pa": 4000}])
        self.assertAlmostEqual(rows[0]["shortfall_pct"], 12.5)
        ranking([b])
        self.assertIsNone(summary([a, b])["common_pa"])
        self.assertEqual(summary([a, b])["in_band"], 1)
        self.assertEqual(summary([a])["common_pa"], 3500)
        with self.assertRaises(ValueError):
            summary([a, a])
