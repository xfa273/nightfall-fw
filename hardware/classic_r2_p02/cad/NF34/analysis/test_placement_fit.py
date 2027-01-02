import unittest

from placement_fit import STATIONS, check, pathkey, plan, summary


class TestFitOptions(unittest.TestCase):
    def test_design_keeps_reference_at_both_gaps(self):
        names = {
            pathkey(k, h, *cond)
            for k in STATIONS
            for cond in plan(k)
            for h in (75, 102)
        }
        self.assertEqual(len(names), 50)
        self.assertIn("NLAAvgDWP55Gap30Bh75n550fit5E130", names)
        self.assertIn("NLAAvgDWP55Gap25Bh102n0fit30", names)
        self.assertIn("NLAAvgDWPHeatAh75n498", names)
        with self.assertRaises(ValueError):
            list(plan("DWPLiftA"))

    def test_zero_speed_removes_air_load_and_checks_shaft_engagement(self):
        k = "DWP55Gap25B"
        n = 0
        fit = 30
        nm = "AAvgDWP55Gap25Bh75"
        key = pathkey(k, 75, n, fit, 1.0)
        cfg = {
            "source": nm,
            "rpm": n,
            "interference_diametral_um": fit,
            "air_scale": 0,
            "modulus_GPa": 1.0,
        }
        source = {
            "geometry": {"n": 14},
            "h": 0.075,
            "load": "AvgDWP55Gap25B.csv",
            "build_gap_mm": 0.25,
        }
        index = {"structure": {nm: source}, "spin": {key: cfg}}
        row = {
            **cfg,
            "load_N": 0,
            "residual_N": 1.0e-12,
            "peak_MPa": 30,
            "peak_hub_MPa": 30,
            "peak_outer_MPa": 1.0,
            "max_up_mm": 0.012,
            "radius_growth_mm": 0.003,
            "peak_r_mm": 0.5,
            "vanes": 14,
            "tets": 100,
        }
        reference = {"pressure_load_N": 1.96, "stress_MPa": 9.4}

        def get():
            return check(k, 75, (n, fit, 1.0), row, index, reference)

        a = get()
        self.assertEqual(a["build_gap_mm"], 0.25)
        self.assertGreater(a["cylinder_at_rest_MPa"], 20)
        self.assertLess(a["cylinder_at_rest_MPa"], 25)
        row["load_N"] = 1.96
        with self.assertRaises(ValueError):
            get()
        row["load_N"] = 0
        source["build_gap_mm"] = 0.30
        with self.assertRaises(ValueError):
            get()
        with self.assertRaises(ValueError):
            list(summary([a]))
        with self.assertRaises(ValueError):
            list(summary([a, a]))
        (pair,) = summary([a, {**a, "mesh_um": 102, "stress_MPa": 15.0}])
        self.assertTrue(pair["peak_above_reference_20_MPa"])
        self.assertEqual(pair["max_hub_MPa"], 30)
