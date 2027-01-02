import unittest
from math import cos, sin

import numpy as np
from spacer import GAPS, MOUNT, POINTS, bounds, group_loads, hull, summarise


class TestSpacer(unittest.TestCase):
    def test_all_phases(self):
        points = np.array(
            [[1.2, 5.9], [16.5, 0.21], [5.3, 0.005], [12.0, 0.11], [6.0, 0.08]]
        )
        compressed = hull(points)
        self.assertLess(len(compressed), len(points))
        for angle in (0, 0.002, 0.012, 0.040):
            a = bounds(compressed, 0.3, 0.08, angle, 0.0012)
            b = bounds(points, 0.3, 0.08, angle, 0.0012)
            for label in ("side_mm", "floor_mm", "top_to_pad_mm", "min_gap_mm"):
                self.assertAlmostEqual(a[label], b[label])
            lo = min(7.52 - (7.3 - z) * cos(angle) - r * sin(angle) for r, z in points)
            self.assertAlmostEqual(a["floor_mm"], lo)
            self.assertAlmostEqual(a["top_to_pad_mm"], 0.3988)
        with self.assertRaises(ValueError):
            bounds(points, 0.25, 0.02, -0.01, 0.001)
        with self.assertRaises(ValueError):
            hull([[-1.0, 1.0], [0.0, 0.0], [1.0, 0.0]])

    def test_contacts_need_all_positions_and_meshes(self):
        ids = {(k, 75): {"thrust_N": 1 + i * 0.1} for i, k in enumerate(POINTS)}
        rows = [
            {
                "mesh_mm": h / 1000,
                "spacer_gap_mm": g,
                "thrust_N": r["thrust_N"],
                "residual_N": 1e-10,
                "min_separation_mm": 0.0,
                "front_reaction_N": 0.2,
                "E_GPa": 20,
                "sheet_mm": 1,
            }
            for r in ids.values()
            for h in MOUNT
            for g in GAPS
        ]
        paired = group_loads(rows, ids)
        self.assertEqual(set(paired), set(POINTS))
        for bad in (
            rows[:-1],
            rows + [rows[0]],
            [dict(rows[0], front_reaction_N=-0.4)] + rows[1:],
        ):
            with self.assertRaises(ValueError):
                group_loads(bad, ids)

    def test_gap_screen_includes_worst_pair(self):
        rec = [
            {
                "case": "DWP55Gap25B",
                "mode": "contact",
                "spacer_gap_mm": 0.3,
                "rotor_um": r,
                "mount_um": h,
                "thrust_N": 1.94,
                "stress_MPa": 9.5,
                "floor_mm": 0.11,
                "min_gap_mm": 0.11,
            }
            for r in (75, 102)
            for h in MOUNT
        ]
        rec[-1].update(floor_mm=0.089, min_gap_mm=0.089)
        (result,) = summarise(rec)
        self.assertEqual(result["limiting_rotor_um"], 102)
        self.assertFalse(result["all_clearances_ge_010"])
        self.assertAlmostEqual(result["remaining_above_010_mm"], -0.011)
        with self.assertRaises(ValueError):
            list(summarise(rec[1:]))
