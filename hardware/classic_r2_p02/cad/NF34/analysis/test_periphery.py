"""The optional integral rim must not deform the neighbouring housing."""

import unittest

import numpy as np
from aeroload import reference_radii
from passage import close_corner, tapered_edge


class TestPeriphery(unittest.TestCase):
    def test_rim_load(self):
        cfg = {"R": 15.9, "inset": 0.65, "deflection": [[16.55, 0.2, 0.054, 0.026]]}
        f = np.array([-0.002, 0.001, 0.003, 0.0001])
        r = np.array([0.5, 15.9, 16.55, 16.601])
        x, edges = reference_radii(r, cfg)
        bins = np.histogram(x, bins=edges, weights=f)[0]
        self.assertAlmostEqual(bins.sum(), f.sum())
        self.assertAlmostEqual(bins[-1], f[1:].sum())
        with self.assertRaises(ValueError):
            reference_radii(np.array([16.65]), cfg)
        with self.assertRaises(ValueError):
            reference_radii(r, {"R": 15.9, "inset": 0.65})

    def test_tapered_vanes_and_rim(self):
        r = np.array([3, 4.85, 10.375, 15.9, 16.55, 17, 23.0])
        z = np.array([-0.4, 0, 0.15, 0.3, 0.375, 0.45, 0.6, 1.05, 1.7, 6.4])
        v = tapered_edge(r, z, 4.85, 15.9, 0.65, 0.3, 0.45, 0.08)[:, 0]
        np.testing.assert_allclose(v[:, 3], [0, 0, 0.04, 0.08, 0.08, 0, 0])
        np.testing.assert_allclose(v[4, 1:6], [0, 0.04, 0.08, 0.04, 0], atol=1e-12)
        np.testing.assert_allclose(v[:, 5:], 0, atol=1e-12)
        np.testing.assert_allclose(v[:, :2], 0)
        self.assertTrue((np.diff(z[None, :] - v, axis=1) > 0).all())
        with self.assertRaises(ValueError):
            tapered_edge(r, z, 4.85, 15.9, 0.65, 0.3, 0.45, 0.31)

    def test_boundary_positions(self):
        root, R, lip, gap, roof, foot = 4.85, 15.90, 0.65, 0.30, 1.05, 0.60
        r = np.array([3, root, 7, 11, 15.4, 15.9, 16.55, 17, 23.0])
        z = np.array([-0.4, 0, 0.30, 0.44, 0.8, 1.05, 1.7, 6.4])
        pitch, b = 2 * np.pi / 14, np.deg2rad(14.0)
        rr = np.clip(r, root, R)
        w = 0.65 / np.cos(b) / rr
        center = -np.tan(b) * np.log(rr / root)
        th = (
            np.column_stack(
                (np.full(len(r), -pitch / 2), -w / 2, w / 2, np.full(len(r), pitch / 2))
            )
            + center[:, None]
        )
        xyz = (
            close_corner(
                r, z, th, pitch, b, center, w, root, R, roof, gap, foot, 0.72, lip
            )
            * 1000
        )
        x, y, height = np.moveaxis(xyz, -1, 0)
        dist = np.hypot(x, y)
        outer = r >= 16.55
        initial = np.broadcast_to(
            (r[:, None] * np.exp(1j * th))[:, :, None], dist.shape
        )
        points = x + 1j * y
        np.testing.assert_allclose(points[outer], initial[outer], atol=1e-10)
        np.testing.assert_allclose(points[:, :, :2], initial[:, :, :2], atol=1e-10)
        np.testing.assert_allclose(
            points[:, 0] * np.exp(1j * pitch), points[:, -1], atol=1e-10
        )
        self.assertLess(np.max(np.abs(height[outer] - z)), 1e-10)
        self.assertAlmostEqual(dist[5, 0, 2], R)
        self.assertAlmostEqual(height[5, 0, 2], gap)
        self.assertLess(dist[5, 1, 2], R)
        # At the inner wall midpoint the meridional blend is a circle.
        length = np.hypot(
            dist[5, 0, 3:6] - (R - foot), height[5, 0, 3:6] - (roof - foot)
        )
        self.assertAlmostEqual(length[-1], foot)
        self.assertAlmostEqual(length[-2], foot)
        self.assertTrue(np.all(np.diff(height, axis=2) > 0))


if __name__ == "__main__":
    unittest.main()
