import unittest
from math import pi

from diameter import from_short, layouts, screen_row
from winding import Motor, at_speed


class DiameterCases(unittest.TestCase):
    def setUp(self):
        self.a = {
            "rpm": 60800,
            "flow_L_min": 4.27,
            "suction_Pa": 3360.0,
            "torque_mNm": 0.45,
            "axial_N": -1.5,
            "vanes": 14,
            "cells": 34146,
        }
        self.b = {**self.a, "suction_Pa": 3310.0, "torque_mNm": 0.449}

    def test_rim_speed(self):
        q = screen_row(14.70, self.a, self.b)
        self.assertAlmostEqual(q["OD_mm"], 29.40)
        self.assertAlmostEqual(q["side_at_rest_mm"], 2.30)
        self.assertAlmostEqual(q["U_m_s"], 14.7 * 60800 * pi / 30000)
        p = at_speed(Motor(), 1e5, 60800, 0.449)
        self.assertAlmostEqual(q["steady_Arms_111_100000"], p.rms_A)
        self.assertAlmostEqual(q["Pa_per_branch_W"], 3310 / (11.1 * p.source_A))

    def test_reject_mismatch(self):
        for k, v in [
            ("rpm", 60700),
            ("flow_L_min", 4.0),
            ("cells", 34147),
            ("vanes", 12),
            ("suction_Pa", -3300),
        ]:
            with self.assertRaises(ValueError):
                screen_row(14.70, self.a, {**self.b, k: v})
        with self.assertRaises(ValueError):
            screen_row(15.00, self.a, self.b)

    def test_combined_layouts(self):
        basic = list(layouts())
        joint = list(layouts(True))
        self.assertEqual(len(basic), 8)
        self.assertEqual(len(set(joint)), 25)
        self.assertEqual(len({r[0] for r in joint}), 25)
        self.assertEqual(len(set(basic) & set(joint)), 5)
        for height in (0.75, 0.93, 1.1, 1.3, 1.5):
            self.assertEqual(
                {r for _, _, r, h in joint if h == height},
                {13.55, 14.7, 15.7, 16.1, 16.55},
            )

    def test_height_changes(self):
        base = dict(
            screen_row(14.70, self.a, self.b), height_mm=0.75, reloaded_MPa=10.0
        )
        high = dict(
            base, height_mm=1.3, reloaded_MPa=13.1, moving_Pa=base["moving_Pa"] * 1.05
        )
        got = from_short([base, high])
        self.assertAlmostEqual(got[1]["increase_pct_moving_Pa"], 5.0)
        self.assertAlmostEqual(got[1]["increase_pct_reloaded_MPa"], 31.0)
        with self.assertRaises(ValueError):
            from_short([base, dict(high, rpm=60500)])

    def test_overvoltage(self):
        a = {**self.a, "torque_mNm": 2.0}
        row = screen_row(14.7, self.a, a)
        self.assertIsNone(row["steady_Arms_111_100000"])
        self.assertIsNone(row["copper_W"])
        self.assertIsNone(row["branch_W"])
