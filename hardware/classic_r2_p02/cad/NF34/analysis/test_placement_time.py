import unittest

from placement_time import EXTENDED, trial


class TestLateLoad(unittest.TestCase):
    def setUp(self):
        self.a = {
            "case": "a",
            "rpm": 55000,
            "flow_L_min": 4.2,
            "zone": "rotating_grid",
            "vanes": 14,
            "cells": 40000,
            "dt_s": 1e-6,
            "time_scheme": "backward",
            "suction_Pa": 3600.0,
            "axial_N": -1.8,
            "torque_mNm": 0.70,
        }
        self.b = dict(
            self.a, case="b", suction_Pa=3620.0, axial_N=-1.85, torque_mNm=0.74
        )
        self.history = {
            key: [
                dict(self.a if i <= 12 else self.b, case=key, rev=i, samples=252)
                for i in range(1, m + 1)
            ]
            for key, m in (("a", 4), ("b", 16))
        }

    def test_averages(self):
        self.assertEqual(len(EXTENDED), 5)
        result = trial(self.a, self.b, 0.30, self.history)
        self.assertEqual(result["late_pressure_Pa"], 3610.0)
        self.assertAlmostEqual(result["late_thrust_N"], 1.825)
        self.assertAlmostEqual(result["late_torque_mNm"], 0.72)
        self.assertGreater(result["late_100k_rms_A"], result["earlier_100k_rms_A"])
        self.assertLess(result["late_200k_rms_A"], result["late_100k_rms_A"])
        self.assertEqual(result["max_repeat_pct"], 0)

    def test_reject_different_settings_or_turns(self):
        with self.assertRaises(ValueError):
            trial(self.a, dict(self.b, rpm=55500), 0.30, self.history)
        self.history["b"][0]["torque_mNm"] += 0.01
        with self.assertRaises(ArithmeticError):
            trial(self.a, self.b, 0.30, self.history)


if __name__ == "__main__":
    unittest.main()
