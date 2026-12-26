"""Check placement-specific PWM comparison without device I/O."""

import unittest
from dataclasses import replace

from placement_start import (
    CARRIERS,
    Air,
    Curve,
    Loaded,
    Motor,
    flow,
    insert,
    steady,
    trial,
)


class PlacementStart(unittest.TestCase):
    def setUp(self):
        self.base = Curve(
            [
                Air(
                    n * 1000,
                    flow(0.9, 1.2 * n**2),
                    1.2 * n**2,
                    0.00023 * n**2,
                    0.00062 * n**2,
                )
                for n in (18, 32, 43, 54, 60, 73)
            ],
            0.9,
        )
        self.pt = Air(55000, flow(0.9, 3615.0), 3615.0, 0.729, 1.896)
        self.c = insert(self.base, self.pt)

    def test_independent_interpolation(self):
        self.assertNotIn(55000, self.base.speeds)
        c = Loaded(self.c, 0.05)
        self.assertAlmostEqual(c(55000).torque, 0.729 + 0.05 * 1.896)
        self.assertAlmostEqual(c.speed_at(3615.0), 55000.0)
        self.assertAlmostEqual(c(42000).pa, self.base(42000).pa)
        with self.assertRaises(ValueError):
            insert(self.base, replace(self.pt, q=self.pt.q + 0.1))
        with self.assertRaises(ValueError):
            insert(self.base, replace(self.pt, thrust=1.0))
        with self.assertRaises(ValueError):
            insert(self.c, self.pt)

    def test_fixed_ramp_over_current(self):
        hz = CARRIERS[0]
        ref = steady(self.c, Motor(), hz, 55000)
        known = {(hz, 11.1, 20.0, 0.0): ref}
        r = trial(self.c, self.pt, 56502, 1.43e-7, known, hz, 11.1, 20.0, 0.0, 1.0)
        self.assertLessEqual(r["steady_rpm"], 55000.0)
        self.assertLess(r["drive_high_rpm"], 55000.0)
        self.assertEqual(r["feedback_status"], "unreachable_rms")
        self.assertGreater(r["linear_max_period_rms_A"], 1.0)
        self.assertGreater(
            r["linear_max_period_rms_A"], r["fixed_2400ms_max_period_rms_A"]
        )
        self.assertGreater(
            r["fixed_2400ms_max_period_rms_A"], r["fixed_4800ms_max_period_rms_A"]
        )
        known[hz, 11.1, 20.0, 0.0]["mean_A"] *= 0.97
        with self.assertRaises(ValueError):
            trial(self.c, self.pt, 56502, 1.43e-7, known, hz, 11.1, 20.0, 0.0, 1.0)
