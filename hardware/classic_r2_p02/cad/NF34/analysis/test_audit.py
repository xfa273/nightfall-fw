"""Control cases for the rotating-grid and electrical envelope calculations."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import turn_budget
from corners import analyze, summarize
from operating import Air, Curve, best
from walls import patch as patch_field
from winding import Motor


class TestAudit(unittest.TestCase):
    def test_shutoff_inlet(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            coords = {"inlet": np.array([[0.1, 0, 0], [0, 0.1, 0]])}
            for field, val in (("phi", "0"), ("U", "(-0 0 -0)")):
                (d / field).write_text(
                    "\n    inlet\n    {\n        value     uniform "
                    + val
                    + ";\n    }\n"
                )
            with self.assertRaises(ValueError):
                patch_field(d / "U", "inlet")
            result = turn_budget.open_faces(d, 14, coords, np.pi / 4)
            self.assertEqual(result["inlet_L_min"], 0)
            self.assertEqual(result["inlet_flux_mNm"], 0)
            (d / "phi").write_text(
                "\n    inlet\n    {\n        value uniform 0.003;\n    }\n"
            )
            np.testing.assert_allclose(
                patch_field(d / "phi", "inlet", 2), [0.003, 0.003]
            )
            (d / "phi").write_text(
                "\n    inlet\n    {\n        value nonuniform List<scalar>\n2\n(\n1\n-3\n)\n;\n    }\n"
            )
            np.testing.assert_equal(patch_field(d / "phi", "inlet", 2), [1, -3])

    def test_angular_momentum(self):
        # In a pair of equal volumes angular momentum scales with radius².
        step = Path("10")
        values = {
            "C": np.array([0.01, 0.0, 0.0, 0.0, 0.02, 0.0]),
            "V": np.array([2e-7, 2e-7]),
            "U": np.array([0.0, 2.0, 0.0, -4.0, 0.0, 0.0]),
        }
        with patch("turn_budget.values", lambda path: values[path.name]):
            result = turn_budget.angular_inventory(step, 14)
        target = 1.2 * 14 * 2e-7 * 200 * (0.01**2 + 0.02**2)
        self.assertAlmostEqual(result / target, 1, places=10)

    def test_swirl_in_turning_frame(self):
        # After a quarter turn the two outflow faces lie on +y.
        # Equal outflow and reentry can still transport angular momentum.
        coords = {"outlet": np.array([[0.02, 0.0, 0.0], [0.02, 0.0, 0.0]])}
        fields = {"phi": np.array([2e-5, -2e-5]), "U": np.array([-4, 7, 0, 0, -7, 0])}
        with patch("turn_budget.patch", lambda path, name, count: fields[path.name]):
            a = turn_budget.open_faces(Path("1"), 14, coords, np.pi / 2)
        self.assertEqual(a["outlet_L_min"], 0)
        self.assertAlmostEqual(a["outlet_flux_mNm"], 1.2 * 1000 * 14 * 2e-5 * 4 * 0.02)

    def test_early_rejection(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / "conditions.json").write_text(
                '{"n":14,"rpm":54000,"dt":0.000001,"periods":5,"unsteady":6300}'
            )
            with self.assertRaisesRegex(ValueError, "no final field"):
                turn_budget.advance(root, root / "clean", 105, 1, 1260)

    def test_all_corners_share_a_test(self):
        curve = Curve(
            [
                Air(50000 * f, 4.0 * f, 3000 * f**2, 0.60 * f**2, 1.8 * f**2)
                for f in (0.36, 0.75, 1.0, 1.46)
            ],
            0.9,
        )
        trials = []
        for limit in (0.95, 0.08):
            m = Motor()
            row = analyze(curve, m, 100000, limit, 180)
            trials.append(row)
            if limit > 0.9:
                ref = best(curve, m, 100000, limit, bins=600)
                self.assertAlmostEqual(row["max_Pa"], ref["pa"], places=5)
                self.assertEqual(row["reaches_3kPa"], 1)
            else:
                self.assertEqual(row["reason"], "below_map")
                self.assertIsNone(row["max_Pa"])
                self.assertEqual(row["reaches_400gf"], 0)
        stats = summarize(trials, 100000)
        self.assertEqual(stats["tested"], 2)
        self.assertEqual(stats["below_map"], 1)
        self.assertEqual(stats["reaches_50krpm"], 1)
        self.assertEqual(stats["voltage_ok_50krpm"], 2)
        self.assertEqual(stats["min_resolved_Pa"], stats["max_resolved_Pa"])


if __name__ == "__main__":
    unittest.main()
