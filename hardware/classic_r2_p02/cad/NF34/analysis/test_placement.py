import unittest
from dataclasses import replace

from electrical import AREA
from operating import Air, flow
from placement import powered, require_case, summary


class PlacementTest(unittest.TestCase):
    def setUp(self):
        self.air = Air(55000, flow(AREA, 3700), 3700, 0.71, 1.95)
        self.meshes = [
            {
                "rpm": 55000,
                "mesh_um": 102,
                "stress_MPa": 9.61,
                "min_gap_mm": 0.18,
                "stress_le_10_and_gap_ge_010": True,
            },
            {
                "rpm": 55000,
                "mesh_um": 75,
                "stress_MPa": 9.59,
                "min_gap_mm": 0.17,
                "stress_le_10_and_gap_ge_010": True,
            },
        ]

    def test_axis_shift_and_two_structural_grids(self):
        a = summary(self.air, self.air, 0.30, self.meshes)
        b = summary(self.air, self.air, 0.25, self.meshes)
        self.assertEqual(
            (a["pad_gap_mm"], a["shaft_engaged_mm"], a["straight_mm"]),
            (0.40, 2.60, 2.42),
        )
        self.assertEqual(
            (b["pad_gap_mm"], b["shaft_engaged_mm"], b["straight_mm"]),
            (0.45, 2.55, 2.37),
        )
        self.assertEqual(b["worst_peak_MPa"], 9.61)
        self.assertEqual(b["min_gap_mm"], 0.17)
        self.assertTrue(b["both_meshes_pass"])
        self.meshes[1].update(stress_MPa=10.013, stress_le_10_and_gap_ge_010=False)
        self.assertFalse(
            summary(self.air, self.air, 0.25, self.meshes)["both_meshes_pass"]
        )
        with self.assertRaises(ValueError):
            summary(self.air, self.air, 0.25, self.meshes[:1])

    def test_leakage_is_recomputed_and_not_assumed(self):
        a = summary(self.air, self.air, 0.3, self.meshes)
        self.assertAlmostEqual(a["leakage_error_pct"], 0.0)
        b = summary(replace(self.air, q=self.air.q * 1.03), self.air, 0.25, self.meshes)
        self.assertAlmostEqual(b["equivalent_CdA_mm2"], 1.03 * AREA)
        self.assertLess(b["leakage_error_pct"], 0.0)
        with self.assertRaises(ValueError):
            summary(replace(self.air, rpm=54000), self.air, 0.30, self.meshes)

    def test_requested_pressure_load_and_new_flow(self):
        p = self.air
        d = round(p.q, 7)
        spec = {
            "nominal_key": "W011",
            "field": "mesh",
            "assembly_gap": 0.25,
            "spr": 1050,
            "revs": 5,
            "rpm": p.rpm,
            "scale": 0.855,
            "q": d,
            "gap": 0.175,
            "support_load": 1.875,
        }
        row = {
            "case": "Dabc",
            "rpm": p.rpm,
            "flow_L_min": format(d, ".7g"),
            "suction_Pa": p.pa,
            "torque_mNm": p.torque,
            "axial_N": -p.thrust,
        }
        args = ("abc", p.rpm, 0.25, {"down_mm_N": 0.04}, "mesh", 1.875, p.q)
        self.assertEqual(require_case(row, spec, *args).q, d)
        for fix in (
            {"assembly_gap": 0.3},
            {"support_load": 1.84},
            {"field": "other"},
            {"gap": 0.17},
        ):
            with self.assertRaises(ValueError):
                require_case(row, spec | fix, *args)
        with self.assertRaises(ValueError):
            require_case(row, spec, *args[:-1], p.q * 0.98)

    def test_direct_torque_frequency_and_additional_friction(self):
        data = list(powered(self.air))
        self.assertEqual(len(data), 240)
        nominal = {
            (r["hz"], r["extra_mm"]): r
            for r in data
            if r["V"] == 11.1 and r["L_uH"] == 20
        }
        amp = nominal[100000, 0]["rms_A"]
        self.assertLess(amp, nominal[100000, 0.05]["rms_A"])
        self.assertGreater(amp, nominal[200000, 0]["rms_A"])
        self.assertAlmostEqual(nominal[100000, 0]["copper_W"], amp**2 * 3.3)
