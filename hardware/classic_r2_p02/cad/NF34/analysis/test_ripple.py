import unittest
from dataclasses import replace
from itertools import pairwise

from electrical import HZ
from operating import Air, Curve
from ripple import minimum_product, same_goal, trace_bound
from winding import Motor, at_speed, cycle


class TestRipple(unittest.TestCase):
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

    def test_pwm_collapse(self):
        a = replace(self.m, inductance_uH=10.0)
        for n in (0, 32000, 54000):
            for d in (0, 0.03, 0.25, 0.6, 0.85, 1.0):
                p = cycle(self.m, n, 50000, d)
                q = cycle(a, n, 100000, d)
                self.assertEqual(p, q)

    def test_bound_encloses_independent_grid(self):
        for f in (HZ[0], 50000, 2e5):
            end = 67000.0
            tol = 0.0003
            b = trace_bound(self.c, self.m, f, end, tol_A=tol)
            self.assertLessEqual(b.upper_A - b.rms_A, tol)
            self.assertAlmostEqual(
                at_speed(self.m, f, b.witness_rpm, self.c.torque(b.witness_rpm)).rms_A,
                b.rms_A,
            )
            for i in range(347):
                n = end * i / 346
                p = at_speed(self.m, f, n, self.c.torque(n))
                self.assertLessEqual(p.rms_A, b.upper_A + 1e-10)
            if f == HZ[0]:
                self.assertLess(b.witness_rpm, end - 2000)

    def test_product_with_voltage_and_torque_screens(self):
        self.assertEqual(minimum_product(self.c, self.m, 73000, 0.95)[0], "voltage")
        self.assertEqual(minimum_product(self.c, self.m, 54000, 0.59)[0], "mean")
        self.assertEqual(minimum_product(self.c, self.m, 32000, 0.95)[0], "below_grid")
        m = replace(self.m, bus_V=12.6)
        label, a, b = minimum_product(self.c, m, 54000, 0.95)
        self.assertEqual(label, "crossing")
        self.assertLess(b / a, 1.002)
        for x, sgn in ((a, -1), (b, 1)):
            bound = trace_bound(
                self.c, m, x * 1e6 / m.inductance_uH, 54000, tol_A=1.0e-6
            )
            self.assertTrue(bound.upper_A <= 0.95 if sgn > 0 else bound.rms_A > 0.95)
        self.assertAlmostEqual(
            minimum_product(self.c, replace(m, inductance_uH=5), 54000, 0.95)[1], a
        )

    def test_heat_and_reachability(self):
        q = list(same_goal(self.c, self.m, 3000.0))
        self.assertEqual(len(q), len(HZ))
        for u, v in pairwise(q):
            self.assertAlmostEqual(u["DC_copper_W"], v["DC_copper_W"], places=9)
            self.assertGreater(u["extra_copper_W"], v["extra_copper_W"])
            self.assertGreater(v["extra_copper_W"], 0)
        with self.assertRaises(ValueError):
            trace_bound(self.c, self.m, HZ[0], 73000)
