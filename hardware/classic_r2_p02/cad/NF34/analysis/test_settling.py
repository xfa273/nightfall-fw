import unittest

from settling import compare


class DriftTest(unittest.TestCase):
    def setUp(self):
        self.a = {
            "case": "a",
            "cells": 1000,
            "rpm": 54000,
            "flow_L_min": 4.27,
            "vanes": 14,
            "dt_s": 1e-6,
            "zone": "rotating_grid",
            "time_scheme": "backward",
            "suction_Pa": 3000,
            "torque_mNm": 0.60,
            "axial_N": -1.50,
        }
        self.b = dict(
            self.a, case="b", suction_Pa=3030, torque_mNm=0.594, axial_N=-1.53
        )
        self.turns = {
            k: [
                dict(self.a if i <= 4 else self.b, case=k, rev=i, samples=252)
                for i in range(1, n + 1)
            ]
            for k, n in (("a", 4), ("b", 16))
        }

    def test_aligned_comparison(self):
        self.turns["b"][0]["suction_Pa"] = 3006
        r = compare(self.a, self.b, self.turns)
        self.assertAlmostEqual(r["max_repeat_pct_suction_Pa"], 0.20)
        self.assertAlmostEqual(r["change_pct_suction_Pa"], 1.0)
        self.assertAlmostEqual(r["change_pct_torque_mNm"], -1.0)
        self.assertAlmostEqual(r["change_pct_axial_N"], 2.0)
        self.assertLess(r["rev15_16_rms_A"], r["rev3_4_rms_A"])
        self.assertAlmostEqual(r["last_four_pct_axial_N"], 0.0)

    def test_mismatch(self):
        with self.assertRaises(ValueError):
            compare(self.a, dict(self.b, cells=2), self.turns)
        with self.assertRaises(ArithmeticError):
            compare(self.a, dict(self.b, suction_Pa=3010), self.turns)
        self.turns["b"].pop(8)
        with self.assertRaises(ValueError):
            compare(self.a, self.b, self.turns)
