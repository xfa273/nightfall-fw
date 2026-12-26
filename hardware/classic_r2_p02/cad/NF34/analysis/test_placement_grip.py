"""Check true engagement, SI load scaling and a closed-form rigid-cylinder limit."""

import unittest
from math import hypot, pi
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from placement_grip import Condensed, identity, stiffness, values


class InstalledGrip(unittest.TestCase):
    def test_identity_includes_actual_engagement(self):
        with TemporaryDirectory() as d:
            load = Path(d) / "AvgDWP55Gap25B.csv"
            load.write_text("sample\n")
            cfg = {
                "load": load.name,
                "rpm": 55000,
                "h": 0.075,
                "build_gap_mm": 0.25,
                "geometry": {
                    "n": 14,
                    "lean": 22,
                    "root": 5.25,
                    "gap": 0.30,
                    "roof": 1.12,
                    "shroud": 0,
                },
            }
            identity0 = identity("DWP55Gap25B", 75, cfg, load)
            self.assertEqual(identity0["engagement_mm"], 2.37)
            load.write_text("changed\n")
            self.assertNotEqual(identity0, identity("DWP55Gap25B", 75, cfg, load))
            cfg.pop("build_gap_mm")
            with self.assertRaises(ValueError):
                identity("DWP55Gap25B", 75, cfg, load)

    def setUp(self):
        a = Condensed.__new__(Condensed)
        a.count = 14
        a.nodes = 50
        a.radius = 0.000485
        a.displacement = np.zeros((2, 3))
        a.normal = np.eye(2) * 1.0e-6
        a.theta = a.axial = np.zeros((2, 2))
        self.a = a
        self.flow = {
            "case": "DWP55Gap30B",
            "rpm": 55000,
            "vanes": 14,
            "lean_deg": 22,
            "axial_N": -2,
            "torque_mNm": 0.8,
        }

    def test_force_balance_and_modulus(self):
        info = {"engagement_mm": 2.42}
        rows = list(values("DWP55Gap30B", 75, info, self.a, self.flow))
        self.assertEqual(len(rows), 11)
        self.assertEqual(rows[0]["state"], "open")
        self.assertIsNone(rows[0]["minimum_friction_ratio"])
        for r in rows[1:]:
            normal = 14 * r["diametral_interference_um"] * r["E_GPa"]
            self.assertAlmostEqual(normal, r["normal_N"])
            demand = hypot(2, 0.8 / 0.485) if r["rpm"] else 0
            self.assertAlmostEqual(r["contact_traction_N"], demand)
            if normal > 0:
                self.assertAlmostEqual(r["minimum_friction_ratio"], demand / normal)
            self.assertAlmostEqual(
                r["mean_required_shear_MPa"],
                hypot(2, 1.6) / (pi * 2.42) if r["rpm"] else 0,
            )
        np.testing.assert_array_equal(self.a.normal, np.eye(2) * 1.0e-6)

    def test_mismatched_inputs(self):
        with self.assertRaises(ValueError):
            stiffness(self.a, 0.0)
        for changes in ({"axial_N": 1}, {"rpm": 49866}, {"lean_deg": 14}):
            with self.assertRaises(ValueError):
                list(values("DWP55Gap30B", 75, {}, self.a, self.flow | changes))
