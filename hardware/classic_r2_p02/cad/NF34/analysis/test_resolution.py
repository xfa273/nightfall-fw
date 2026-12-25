import unittest

from resolution import BASE, DESIGN, PAIRS, check, paired


class MeshPairs(unittest.TestCase):
    def setUp(self):
        self.pair = PAIRS[0]
        self.cases = {"flow": {}, "moving": {}}
        self.measured = {}
        for i, key in enumerate(self.pair.runs):
            self.cases["flow"][BASE[i]] = {
                "nominal_key": DESIGN[i],
                "n": 14,
                "q": 4.27,
                "rpm": 54000,
                "scale": 0.855,
                "spr": 1050,
                "field": "load_" + DESIGN[i],
            }
            self.cases["moving"][key] = {
                "source": BASE[i],
                "time_scheme": "backward",
                "revs": 4,
                "spr": 1260,
            }
            self.measured[key] = {
                "case": key,
                "rpm": 54000,
                "flow_L_min": 4.27,
                "cells": 37000,
                "max_Co": 1.0,
                "vanes": 14,
                "periodic_multiplier": 14,
                "dt_s": 1 / (1260 * 900),
                "steps": 5040,
                "axial_N": -1.8,
                "suction_Pa": 3400 + 100 * i,
                "torque_mNm": 0.70 - 0.10 * i,
            }

    def test_pressure_and_power(self):
        result = paired(self.pair, self.cases, self.measured, None)
        self.assertAlmostEqual(result["ring_vs_open_pct_torque_mNm"], -100 / 7)
        self.assertAlmostEqual(result["ring_vs_open_pct_suction_Pa"], 100 / 34)
        self.assertGreater(result["ring_vs_open_pct_Pa_per_bus_W"], 0)
        self.assertLess(result["ring_vs_open_pct_copper_W"], 0)
        self.assertEqual(result["M150_vs_base_pct_copper_W"], 0)

    def test_refinement_cannot_change_preload(self):
        key = self.pair.runs[1]
        record = self.measured[key]
        for diff in (
            {"q": 3.8},
            {"field": "other"},
            {"scale": 0.86},
            {"wall_first_mm": 0.009},
        ):
            self.cases["flow"]["trial"] = {**self.cases["flow"][BASE[1]], **diff}
            self.cases["moving"][key]["source"] = "trial"
            with self.assertRaises(ValueError):
                check(self.pair, 1, self.cases, record)

    def test_time_and_periodicity(self):
        for diff in (
            {"steps": 1260},
            {"dt_s": 8e-7},
            {"periodic_multiplier": 1},
            {"case": "other"},
        ):
            r = {**self.measured[self.pair.runs[0]], **diff}
            with self.assertRaises(ValueError):
                check(self.pair, 0, self.cases, r)


if __name__ == "__main__":
    unittest.main()
