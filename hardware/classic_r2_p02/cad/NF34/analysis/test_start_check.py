import unittest
from math import isclose

from electrical import HZ, LIMIT, REFERENCE_PA
from operating import Air, Curve
from start_check import evaluate, trials
from winding import Motor


class StartupComparison(unittest.TestCase):
    def setUp(self):
        self.c = Curve(
            [
                Air(54000 * s, 4.27 * s, 3530 * s**2, 0.69 * s**1.86, 1.84 * s**2)
                for s in (0.33, 0.5, 0.6, 0.8, 1, 1.1, 1.25, 1.35)
            ],
            0.90,
        )
        self.J = 1.43e-7

    def test_previous_fixed_duty_is_diagnostic(self):
        r = evaluate(self.c, self.J, 54000, HZ[0], None, Motor())
        self.assertEqual(r["feedback_status"], "not_requested")
        self.assertIsNone(r["feedback_max_bound_A"])
        self.assertFalse(r["steady_in_mounted_band"])
        self.assertAlmostEqual(r["quantized_duty"], 700 / 1001, 10)
        self.assertGreater(r["locked_period_rms_A"], r["linear_max_period_rms_A"])
        self.assertGreater(r["linear_time_over_1A_ms"], 100)
        self.assertGreater(r["linear_peak_A"], r["linear_max_10ms_rms_A"])

    def test_matched_endpoint(self):
        r = evaluate(self.c, self.J, 57000, HZ[0], REFERENCE_PA, Motor())
        self.assertTrue(r["steady_in_mounted_band"])
        self.assertEqual(r["feedback_status"], "reached")
        self.assertGreaterEqual(REFERENCE_PA, r["steady_Pa"])
        self.assertLess(REFERENCE_PA - r["steady_Pa"], 20)
        self.assertGreater(r["linear_max_period_rms_A"], LIMIT)
        self.assertLessEqual(r["feedback_max_bound_A"], LIMIT)
        self.assertGreater(r["feedback_t95_ms"], r["linear_t95_ms"])
        self.assertLess(abs(r["linear_residual_J"]), 1.0e-4)

    def test_unsupported_band(self):
        with self.assertRaises(ValueError):
            evaluate(self.c, self.J, 31000, HZ[0], None, Motor())
        r = evaluate(self.c, self.J, 57000, HZ[0], 3500.0, Motor())
        self.assertTrue(r["feedback_status"].startswith("unreachable"))
        self.assertIsNone(r["feedback_t95_ms"])

    def test_scenarios_have_distinct_inertia_or_load(self):
        items = list(trials())
        self.assertEqual(len(items), len(set(items)))
        self.assertEqual(len(items), 26)
        self.assertEqual(sum(1 for _, _, _, j in items if isclose(j, 1.25)), 2)
