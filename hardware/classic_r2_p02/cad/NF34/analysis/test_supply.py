import unittest
from dataclasses import replace
from math import isclose

from electrical import LIMIT
from operating import Air, Curve
from supply import holding, limits
from winding import Motor


class SupplyTests(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.curve = Curve(
            [
                Air(
                    n * 1000,
                    4.27 * n / 54,
                    3530 * (n / 54) ** 2,
                    0.70 * (n / 54) ** 1.8,
                    1.8 * (n / 54) ** 2,
                )
                for n in (18, 28, 32, 43, 50, 54, 60, 67, 73)
            ],
            0.9,
        )
        self.bounds = {102: (57500, "stress"), 75: (56000, "stress")}

    def apply(self, m, f=100000, limit=LIMIT):
        return limits({"one": self.curve}, {"one": self.bounds}, m, f, limit)[0]

    def test_supply_can_tighten_rms_at_fixed_torque(self):
        a = holding(self.curve, self.m, 100000, 56000)
        b = holding(
            self.curve, replace(self.m, inductance_uH=5, bus_V=12.6), 100000, 56000
        )
        self.assertAlmostEqual(a["mean_A"], b["mean_A"], 8)
        self.assertEqual(a["path_095"], "under")
        self.assertEqual(b["path_095"], "over")
        self.assertLess(a["copper_W"], b["copper_W"])
        self.assertAlmostEqual(b["copper_W"], 3.3 * b["rms_A"] ** 2, 8)

    def test_both_grids_bind_before_electrical_limit(self):
        a = self.apply(self.m)
        self.assertEqual(a["rpm"], 56000)
        self.assertEqual(a["reason"], "cap")
        self.assertEqual(a["shortfall_pct"], 0)

    def test_equal_frequency_inductance_products(self):
        low = replace(self.m, inductance_uH=5, bus_V=12.6)
        high = replace(low, inductance_uH=10)
        a = self.apply(low)
        b = self.apply(high, 50000)
        self.assertTrue(isclose(a["rpm"], b["rpm"], abs_tol=0.11))
        self.assertLess(a["rpm"], 56000)
        self.assertLessEqual(a["rms_A"], LIMIT + 1e-7)
        self.assertGreater(self.apply(low, limit=0.99)["rpm"], a["rpm"])

    def test_missing_mount(self):
        with self.assertRaises(ValueError):
            limits({"one": self.curve}, {}, self.m, 100000, LIMIT)
