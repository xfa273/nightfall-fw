import unittest

from rims import compare_fixed, dominates
from winding import Motor


def case(p=3500, t=0.6, **overrides):
    return {
        "rpm": 54000,
        "pressure": "static",
        "suction_Pa": p,
        "flow_L_min": 4.27,
        "torque_mNm": t,
        "axial_N": -1.81,
        "cells": 37761,
        "vanes": 14,
    } | overrides


class TestRimPairs(unittest.TestCase):
    def test_same_point(self):
        row = compare_fixed(case(3600), case())
        self.assertAlmostEqual(row["moving_air_W"], 3500 * 4.27 / 60000)
        self.assertAlmostEqual(row["moving_shaft_W"], 3.392920065876976)
        self.assertAlmostEqual(row["min_Pa_per_mNm"], 3500 / 0.6)
        self.assertAlmostEqual(row["copper_W_100k"], 3.3 * row["rms_A_100000"] ** 2)
        self.assertAlmostEqual(row["mean_A_100k"], 0.06 + 0.6 / 1.09)
        self.assertLess(row["rms_A_100000"], row["rms_A_999"])
        self.assertGreater(row["branch_W_100k"], row["moving_shaft_W"])
        self.assertFalse(dominates(row, row))

    def test_dominance_requires_both_flows(self):
        a = compare_fixed(case(3600), case())
        b = compare_fixed(case(3600), case(3499))
        c = compare_fixed(case(3601, 0.58), case(3499))
        self.assertTrue(dominates(a, b))
        self.assertFalse(dominates(a, c))
        self.assertFalse(dominates(c, a))

    def test_bad_pairs(self):
        for v in [
            case(flow_L_min=4.3),
            case(rpm=56000),
            case(t=-0.1),
            case(cells=40000),
            case(vanes=13),
        ]:
            with self.assertRaises(ValueError):
                compare_fixed(case(), v)

    def test_no_voltage(self):
        r = compare_fixed(case(), case(), Motor(bus_V=5))
        self.assertIsNone(r["duty_100k"])
        self.assertIsNone(r["rms_A_999"])
