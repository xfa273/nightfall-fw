"""Prescribed-flow comparisons deliberately separate placement and meshing."""

import unittest
from math import pi

from placement_step import compare, initialization, same_height_inputs


class MatchedHeightTest(unittest.TestCase):
    def setUp(self):
        self.meta = {}
        self.rows = {}
        for suffix in ("30", "25"):
            h = int(suffix) / 100
            self.meta[suffix] = {
                "assembly_gap": h,
                "gap": h - 0.07,
                "hub_top": h - 0.07 + 5.9,
                "roof": h - 0.07 + 0.82,
                "rpm": 55000,
                "q": 4.22,
            }
            for scheme, spr in (("structured", 1260), ("step205", 4600)):
                self.rows[scheme, suffix] = {
                    "case": scheme + suffix,
                    "rpm": 55000,
                    "flow_L_min": 4.22,
                    "periodic_multiplier": 14,
                    "vanes": 14,
                    "cells": 37000,
                    "zone": "rotating_grid",
                    "gap_mm": h - 0.07,
                    "steps": 4 * spr,
                    "dt_s": 60 / (spr * 55000),
                    "suction_Pa": 3500
                    + (100 if suffix == "25" else 0)
                    + (35 if spr == 4600 else 0),
                    "torque_mNm": 0.70,
                    "axial_N": -1.9,
                    "last_rev_change_Pa": 1.0,
                    "last_rev_change_mW": 0.005 * pi * 55000 / 30,
                }

    def test_effect_and_method_comparison(self):
        same_height_inputs(self.meta["30"], self.meta["25"])
        first, lower, base, alt = list(compare(self.rows, self.meta))
        self.assertEqual(first["delta_to_030_Pa"], 0)
        self.assertEqual(lower["delta_to_030_Pa"], 100)
        self.assertAlmostEqual(base["vs_structured_Pa_pct"], 1.0)
        self.assertAlmostEqual(alt["delta_to_030_Pa"], 100)
        self.assertAlmostEqual(alt["last_turn_change_mNm"], 0.005)
        self.assertAlmostEqual(alt["Pa_per_bus_W"], 3635 / alt["bus_W"])

    def test_only_initializer_length_changes(self):
        short, long = "CadW55G30Ref", "CadW55G30"
        cfg = {
            "tetra": {short: {"steps": 400}, long: {"steps": 1000}},
            "moving_tetra": {"D" + k: {"source": k} for k in (short, long)},
        }
        ref = self.rows["step205", "30"]
        primary = {short: ref, long: dict(ref, suction_Pa=3541)}
        rolling = {"D" + k: r for k, r in primary.items()}
        rows = list(initialization(cfg, primary, rolling))
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[3]["delta_Pa"], 6)
        self.assertEqual(rows[1]["steady_steps"], 1000)
        cfg["tetra"][long]["other"] = True
        with self.assertRaises(ValueError):
            list(initialization(cfg, primary, rolling))

    def test_reject_changed_height_or_leakage(self):
        for key in ("q", "gap", "hub_top", "roof"):
            wrong = self.meta["25"].copy()
            wrong[key] += 0.001
            with self.assertRaises(ValueError):
                same_height_inputs(self.meta["30"], wrong)
        self.rows["step205", "30"]["flow_L_min"] = 4.21
        with self.assertRaises(ValueError):
            list(compare(self.rows, self.meta))
