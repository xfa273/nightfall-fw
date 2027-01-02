"""Reference areas, symmetry and force conversion of track_load."""

import unittest
from math import pi

import numpy as np
from shapely import box
from track_load import integrate, ring_parts


class Track(unittest.TestCase):
    def setUp(self):
        self.r = np.array([0.45, 4.0, 9.0])
        self.a = box(-22.0, -35.0, 30.0, 26.0)

    def test_uniform(self):
        a = box(-25.0, -30.0, 25.0, 30.0)
        row = integrate(a, self.r, np.zeros((2, 3)), 400 * 98.0665 / 30)
        self.assertAlmostEqual(row["estimated_gf"], 400.0, places=9)
        self.assertAlmostEqual(row["centre_x_mm"], 0.0)
        self.assertAlmostEqual(row["centre_y_mm"], 0.0)
        self.assertAlmostEqual(
            row["area_cm2"],
            sum(row[k] for k in ("inner_fill_cm2", "resolved_cm2", "extended_cm2")),
        )

    def test_hotspot(self):
        offset = np.array([[300.0, 220.0, 350.0], [0.0, 0.0, 0.0]])
        out = integrate(self.a, self.r, offset, 2800.0)
        area = self.a.area
        self.assertAlmostEqual(out["shape_delta_Pa"], 300 * pi * 16 / area)
        self.assertAlmostEqual(
            out["centre_x_mm"], 4 * 2800 * area / (2800 * area + 300 * pi * 16)
        )
        self.assertAlmostEqual(
            out["centre_y_mm"], -4.5 * 2800 * area / (2800 * area + 300 * pi * 16)
        )
        self.assertLess(out["angular_min_pct"], out["delta_pct"])
        self.assertLess(out["delta_pct"], out["angular_max_pct"])

    def test_clipping(self):
        poly = box(-3.0, -4.0, 7.0, 9.0)
        # Last two disks enclose the entire rectangle. Moments sum exactly.
        parts = ring_parts(poly, (1.0, 4.0, 8.0, 20.0, 25.0))
        np.testing.assert_allclose(parts.sum(axis=0), [130, 260, 325], atol=1.0e-8)
        self.assertAlmostEqual(parts[0, 0], pi)
        self.assertAlmostEqual(parts[-1, 0], 0.0)
        out = integrate(
            poly, [0.45, 1.0, 4.0, 8.0, 20.0, 25.0], np.full((5, 3), -40.0), 400.0
        )
        self.assertAlmostEqual(out["delta_pct"], -10.0)
        self.assertAlmostEqual(out["extended_cm2"], 0.0)

    def test_inputs(self):
        for rings in [(1.0, 1.0), (3.0, 2.0), (0.0, 4.0)]:
            with self.assertRaises(ValueError):
                ring_parts(self.a, rings)
        with self.assertRaises(ValueError):
            ring_parts(box(2, 3, 4, 5), (1.0, 2.0, 3.0))
        with self.assertRaises(ValueError):
            integrate(
                self.a, self.r, np.array([[0.0, 0.0, 1.0], [4.0, 0.0, 2.0]]), 1300.0
            )


if __name__ == "__main__":
    unittest.main()
