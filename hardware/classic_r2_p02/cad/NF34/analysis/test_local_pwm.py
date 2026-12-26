import unittest
from dataclasses import replace

from local_pwm import analyze, local_cross, overlap, power
from operating import Air
from winding import Motor, at_speed


class LocalPWMTest(unittest.TestCase):
    def test_crossing_is_local(self):
        m = Motor(bus_V=12.6)
        n, t = 55000, 0.70
        state, lo, hi = local_cross(m, n, t, 0.95)
        self.assertEqual(state, "crossing")
        self.assertGreater(lo, 0.5)
        self.assertLess(hi, 2)
        for f in (50000, 100000, 200000):
            small = replace(m, inductance_uH=1e6 * lo / f)
            large = replace(m, inductance_uH=1e6 * hi / f)
            self.assertGreater(at_speed(small, f, n, t).rms_A, 0.95)
            self.assertLessEqual(at_speed(large, f, n, t).rms_A, 0.95)
        self.assertLess(local_cross(m, n, t, 1.0)[2], lo)

    def test_infeasible_and_wide_band(self):
        m = Motor()
        self.assertEqual(local_cross(m, 50000, 1, 0.9)[0], "mean")
        self.assertEqual(local_cross(Motor(bus_V=4), 50000, 0.7, 0.95)[0], "voltage")
        self.assertEqual(local_cross(m, 50000, 0.04, 0.95)[0], "below_grid")
        with self.assertRaises(ValueError):
            local_cross(m, 0, 0.7, 0.95)
        self.assertIsNone(power(m, 50000, 2.5, 100000))

    def test_crossing_power(self):
        m = Motor()
        a, b = (power(m, 55000, 0.72, f) for f in (100000, 200000))
        x = overlap(a, b)
        t = x["crossover_each_us"]
        self.assertGreater(t, 0)
        self.assertLess(b["rms_A"], a["rms_A"])
        self.assertAlmostEqual(
            a["bus_W"] + a["overlap_W_per_us"] * t,
            b["bus_W"] + b["overlap_W_per_us"] * t,
        )
        with self.assertRaises(ValueError):
            overlap(a, dict(b, rpm=54000))

    def test_extra_bearing_torque(self):
        p = Air(55000, 4.2, 3612, 0.72, 1.89)
        a, b = analyze("test", 0.30, p, Motor(bus_V=12.6), 0)
        c, d = analyze("test", 0.30, p, Motor(bus_V=12.6), 0.05)
        self.assertEqual((len(a), len(b)), (2, 4))
        self.assertAlmostEqual(c[0]["needed_mNm"] - a[0]["needed_mNm"], p.thrust * 0.05)
        self.assertGreater(c[0]["high_fL_ohm"], a[0]["high_fL_ohm"])
        for u, v in zip(b, d, strict=True):
            self.assertLess(u["100k_rms_A"], v["100k_rms_A"])
            self.assertLess(u["200k_copper_W"], v["200k_copper_W"])


if __name__ == "__main__":
    unittest.main()
