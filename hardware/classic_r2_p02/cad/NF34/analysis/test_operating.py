"""Tests with synthetic curves; the numbers in these checks are not predictions."""

import unittest
from math import pi

from operating import Air, Curve, best, flow, force_gf, ramp, steady, system_point
from winding import Motor


class TestOperation(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.c = Curve(
            [
                Air(30000 * r, 2.5 * r, 1250 * r**2, 0.26 * r**1.8, 0.6 * r**2)
                for r in (0.5, 1, 1.5, 2, 2.5)
            ],
            2.5 / flow(1, 1250),
        )

    def test_leakage(self):
        pts = [
            Air(32000, q, 1400 - 10 * q, 0.25 + 0.01 * q, 0.7 - 0.02 * q)
            for q in (0, 5, 10)
        ]
        for q in (0.0, 1.0, 5.0, 7.5, 10.0):
            area = q / flow(1, 1400 - 10 * q)
            x = system_point(pts, area)
            self.assertAlmostEqual(x.q, q)
            self.assertAlmostEqual(x.pa, 1400 - 10 * q)
            self.assertAlmostEqual(x.torque, 0.25 + 0.01 * q)
        with self.assertRaises(ValueError):
            system_point(pts, 5.0)

    def test_scaling(self):
        for n in (15000, 31000, 45000, 59000, 75000):
            x = self.c(n)
            self.assertAlmostEqual(x.pa, 1250 * (n / 30000) ** 2)
            self.assertAlmostEqual(x.torque, 0.26 * (n / 30000) ** 1.8)
            self.assertAlmostEqual(self.c.speed_at(x.pa), n)
        with self.assertRaises(ValueError):
            self.c(76000)
        self.assertAlmostEqual(force_gf(1307.5533333333), 400)

    def test_energy(self):
        for hz in (1e6 / 1001, 20000, 50000, 100000):
            op = best(self.c, self.m, hz, 0.9)
            self.assertAlmostEqual(op["rms_A"], 0.9)
            self.assertEqual(op["active"], "rms")
            self.assertGreater(op["direct_start_rms_A"], 1)
            self.assertAlmostEqual(op["shaft_W"], op["torque"] * op["rpm"] * pi / 30000)
            self.assertEqual(best(self.c, self.m, hz, 0.9, 30000)["active"], "rpm")
            self.assertIsNone(steady(self.c, Motor(bus_V=7.0), hz, 65000))
            out = ramp(self.c, self.m, hz, 0.9, 1e-7, 30000)
            self.assertGreater(out["bus_J"], out["kinetic_J"] + out["copper_J"])
            self.assertAlmostEqual(out["copper_J"], 0.9**2 * 3.3 * out["seconds"])
            self.assertEqual(
                best(self.c, Motor(bus_V=7.0), hz, 0.95)["active"], "voltage"
            )


if __name__ == "__main__":
    unittest.main()
