"""Preserve rotor identity when switching between family maps."""

import tempfile
import unittest
from pathlib import Path

from operating import Curve
from ranking import save_motion_map
from selection import SPEEDS, make_map, read


def synthetic(code, vanes, height, k):
    table = {}
    for speed in SPEEDS:
        x = speed / 54
        for tag, q in zip("ZRH", (0.0, 4.27, 14.8), strict=True):
            source = f"N{code}{tag}{speed}"
            table[source] = {
                "case": source,
                "model": "unsteady",
                "periodic_multiplier": vanes,
                "vanes": vanes,
                "rpm": speed * 1000,
                "flow_L_min": q * x,
                "blade_height_mm": height,
                "lean_deg": 14,
                "root_mm": 4.85,
                "tip_radius_mm": 15.9,
                "disc_radius_mm": 16.55,
                "suction_Pa": x * x * k,
                "torque_mNm": 0.62 * x * x,
                "axial_N": -1.85 * x * x,
                "max_Co": 0.7,
                "last_rev_change_Pa": 0.01,
                "last_rev_change_mW": 0.001,
            }
    return table


class TestPrimary(unittest.TestCase):
    def setUp(self):
        self.table = synthetic("M150", 14, 0.75, 3000) | synthetic(
            "C123", 12, 0.70, 3500
        )

    def test_profile_and_motion(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            path = root / "fan_map.csv"
            make_map(self.table, path, "C123")
            self.assertAlmostEqual(Curve.read(path, 0.9)(54000).pa, 3500)
            make_map(self.table, path)
            self.assertAlmostEqual(Curve.read(path, 0.9)(54000).pa, 3000)
            t = {s: dict(r, case="D" + s[1:]) for s, r in self.table.items()}
            save_motion_map(root, t, code="C123")
            results = read(root / "Moving" / "fan_map.csv")
            self.assertEqual(len(results), 3 * len(SPEEDS))
            self.assertEqual(results["DC123R54"]["source"], "NC123R54")
            self.assertTrue(all(k.startswith("DC123") for k in results))

    def test_mixed_shape(self):
        with tempfile.TemporaryDirectory() as d:
            self.table["NC123H32"]["root_mm"] += 0.5
            with self.assertRaisesRegex(ValueError, "NC123H32"):
                make_map(self.table, Path(d) / "fan_map.csv", "C123")


if __name__ == "__main__":
    unittest.main()
