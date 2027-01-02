"""Check cache identity, fit units and the torque path at the hub."""

import unittest
from math import hypot
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from operating import Air, Curve
from shaft_fit import Condensed, points, recover, results, signature, store


class ShaftComparison(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.file = Path(self.tmp.name) / "sample.npz"
        self.load = Path(self.tmp.name) / "NW011R54.csv"
        self.load.write_text("pressure example\n")
        self.geom = {"root": 5.25, "roof": 1.12, "gap": 0.3, "n": 14}
        self.info = signature("W011", self.geom, self.load)
        model = Condensed.__new__(Condensed)
        model.count = 14
        model.nodes = 21
        model.radius = 0.000485
        model.normal = 1e-6 * np.eye(2)
        model.axial = model.theta = np.zeros((2, 2))
        model.displacement = np.array([[2, 0, 0], [3, 0, 0]]) * 1e-6
        store(self.file, self.info, model)
        self.curve = Curve(
            [
                Air(n * 1000, n / 12, 1.2 * n * n, 0.00021 * n * n, 0.0006 * n * n)
                for n in (18, 32, 50, 54, 67, 73)
            ],
            0.9,
        )

    def test_wheel_signature(self):
        self.assertEqual(self.info["height_mm"], 0.82)
        out = recover(self.file, self.info)
        self.assertEqual(out.count, 14)
        self.assertEqual(out.nodes, 21)
        with self.assertRaises(ValueError):
            signature("M150", self.geom, self.load)
        self.load.write_text("another pressure histogram\n")
        with self.assertRaises(ValueError):
            recover(self.file, signature("W011", self.geom, self.load))
        out.normal[0, 1] = 0.5
        store(self.file, self.info, out)
        with self.assertRaises(ValueError):
            recover(self.file, self.info)

    def test_real_fit_units(self):
        model = recover(self.file, self.info)
        pt = self.curve(54000)
        a, b, c = list(results("W011", model, "R54", pt, (0, 5, 10)))
        self.assertIsNone(a["minimum_friction_ratio"])
        self.assertEqual(a["state"], "open")
        self.assertAlmostEqual(b["normal_N"], 7.0)
        self.assertEqual(b["nodes_in_contact"], 1)
        self.assertAlmostEqual(c["normal_N"], 70.0)
        self.assertAlmostEqual(
            c["minimum_friction_ratio"], hypot(pt.thrust, pt.torque / 0.485) / 70
        )
        self.assertAlmostEqual(c["surface_force_N"], hypot(pt.thrust, pt.torque / 0.50))
        self.assertAlmostEqual(
            c["mean_required_shear_MPa"], c["surface_force_N"] / (2.42 * np.pi)
        )

    def test_interpolated_load_check(self):
        x = self.curve(56000)
        m = {"rpm": x.rpm, "pa": x.pa, "thrust_N": x.thrust, "aero_mNm": x.torque}
        limits = {"electrical": m, "br07_10_both": m}
        checks = dict(points(self.curve, self.curve(54000), limits))
        self.assertEqual(len(checks), 6)
        self.assertAlmostEqual(checks["3kPa"].rpm, 50000, 5)
        self.assertEqual(checks["electrical"], x)
        m["aero_mNm"] += 0.01
        with self.assertRaises(ValueError):
            list(points(self.curve, self.curve(54000), limits))
