import unittest
from dataclasses import replace

from electrical import HZ
from operating import Air, Curve
from paired_demand import demand, settings, summarize, sweep
from winding import Motor


class PairedTest(unittest.TestCase):
    def setUp(self):
        self.curve = Curve(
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
        self.m = Motor()

    def test_matching_pairs(self):
        params = list(settings())
        self.assertEqual(len(set(params)), 864)
        m2 = replace(self.m, bus_V=12.6)
        x = sweep({0.9: self.curve}, [(self.m, 0.9), (m2, 0.9)], 100000, 3000)
        a = summarize(x, x)
        self.assertEqual(a["both"], 2)
        self.assertEqual(a["ref_only"], 0)
        self.assertEqual(a["copper_lower"], 0)
        self.assertEqual(a["input_saving_max_pct"], 0.0)
        self.assertLess(a["max_holding_A_if_under"], 0.95)
        with self.assertRaises(ValueError):
            summarize(x, {(m2, 0.9): x[m2, 0.9]})
        with self.assertRaises(ValueError):
            sweep({0.9: self.curve}, [(m2, 0.9), (m2, 0.9)], 20000, 3000)

    def test_no_invented_targets(self):
        self.assertEqual(demand(self.curve, self.m, 100000, 200)["status"], "map")
        self.assertEqual(demand(self.curve, self.m, 100000, 10000)["status"], "map")
        low = replace(self.m, bus_V=6.0)
        bad = demand(self.curve, low, 100000, 3000)
        self.assertEqual(bad["status"], "voltage")
        self.assertIsNone(bad["holding_rms_A"])
        with self.assertRaises(ValueError):
            demand(self.curve, self.m, -1, 3000)

    def test_both_constraint_and_improvement(self):
        x = demand(self.curve, self.m, 100000, 3000)
        y = demand(self.curve, self.m, HZ[0], 3000)
        z = demand(self.curve, replace(self.m, bus_V=12.6), HZ[0], 3000)
        self.assertEqual(z["status"], "over")
        self.assertGreater(z["path_lower_A"], 0.95)
        self.assertLessEqual(x["holding_rms_A"], x["path_lower_A"])
        self.assertLessEqual(x["path_upper_A"], 0.95)
        s = summarize({1: x, 2: z, 3: x, 4: z}, {1: y, 2: y, 3: z, 4: z})
        self.assertEqual(
            (s["test_only"], s["ref_only"], s["both"], s["neither"]), (1, 1, 1, 1)
        )
        self.assertEqual(s["copper_lower"], 1)
        self.assertGreater(s["copper_saving_min_pct"], 10)
        self.assertIsNone(summarize({1: x}, {1: z})["input_saving_min_pct"])

    def test_path_can_fail_below_endpoint_limit(self):
        pa = self.curve(67000).pa
        m = replace(self.m, bus_V=11.1)
        r = demand(self.curve, m, HZ[0], pa)
        s = demand(self.curve, m, HZ[0], pa, cap=r["holding_rms_A"] + 0.0004)
        self.assertEqual(s["status"], "over")
        self.assertGreater(s["path_lower_A"], s["holding_rms_A"])
        q = summarize({1: s}, {1: s}, cap=r["holding_rms_A"] + 0.0004)
        self.assertEqual(q["endpoint_only"], 1)
