"""Synthetic recordings only."""

import unittest
from math import sqrt

import numpy as np
from winding_trace import audit


class TestTrace(unittest.TestCase):
    def test_ramp(self):
        x = np.linspace(0, 2, 125) ** 1.1
        y = 2 * x
        s, rows = audit(x, y, 5, 2, 0.5, start=0.15, stop=1.97)
        self.assertEqual(s["cycles"], 9)
        self.assertAlmostEqual(s["unused_tail_s"], 0.02)
        self.assertAlmostEqual(s["motor_mean_A"], 2.1)
        self.assertAlmostEqual(s["copper_J"], 8 * (1.95**3 - 0.15**3) / 3)
        self.assertAlmostEqual(s["peak_absolute_sample_A"], 3.9)
        self.assertAlmostEqual(rows[0, 3], sqrt(4 * (0.35**3 - 0.15**3) / 0.6))

    def test_periods(self):
        t = np.linspace(0, 4e-5, 81)
        current = np.maximum(0, 1 - abs(np.mod(t * 1e5, 1) - 0.5) * 2)
        current[20:61] *= 2
        q, tbl = audit(t, current, 1.0e5)
        self.assertEqual(q["cycles_over_threshold"], 2)
        self.assertAlmostEqual(q["longest_over_threshold_s"], 2.0e-5)
        self.assertAlmostEqual(q["max_period_rms_A"], 2.0 / sqrt(3))
        self.assertAlmostEqual(q["motor_rms_A"], sqrt(10 / 12))
        np.testing.assert_allclose(tbl[:, 4], [1, 2, 2, 1])

    def test_reject(self):
        for t, i, f in (
            ([0, 0.1, 0.9, 1], [1, 2, 3, 4], 1),
            ([0, 0, 2], [1, 2, 3], 1),
            ([0, 1, 2], [1, 2, 3], 5),
            ([0, 1, 2], [1, np.nan, 3], 0.5),
        ):
            with self.assertRaises(ValueError):
                audit(t, i, f)
