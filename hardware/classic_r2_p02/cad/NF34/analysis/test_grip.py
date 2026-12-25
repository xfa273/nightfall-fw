"""Checks of the small-deflection bore-contact and shaft demand conventions."""

import unittest
from math import pi

import numpy as np

from bore_contact import Condensed, mechanical_demand


class TestGrip(unittest.TestCase):
    def test_force_units(self):
        p = mechanical_demand(3, 2, 1.0, 4)
        self.assertEqual(p["tangential_N"], 4)
        self.assertEqual(p["surface_force_N"], 5)
        self.assertAlmostEqual(p["mean_required_shear_MPa"], 5 / (4 * pi))

    def test_open_and_engaged(self):
        # A two-node sleeve with diagonal compliance 1 and 2 microns / N
        # and zero coupling of tangential load into the radial response.
        c = Condensed.__new__(Condensed)
        c.count = 4
        c.nodes = 2
        c.radius = 0.0005
        c.normal = 1e-6 * np.diag([1, 2])
        c.theta = np.zeros((2, 2))
        c.axial = np.zeros((2, 2))
        c.displacement = np.array([[2, 0, 0], [4, 0, 0]]) * 1e-6
        r = c.estimate(0, 0, 0, 6.0)
        self.assertEqual(r["nodes_in_contact"], 2)
        self.assertAlmostEqual(r["normal_N"], 18.0)
        r = c.estimate(54000, 0.4, 0.15, 6.0)
        self.assertEqual(r["nodes_in_contact"], 1)
        self.assertAlmostEqual(r["max_separation_um"], 1.0)
        self.assertAlmostEqual(r["normal_N"], 4.0)
        self.assertAlmostEqual(r["minimum_friction_ratio"], 0.125)
        self.assertEqual(c.estimate(54000, 0.4, 0.15, 2.0)["state"], "open")


if __name__ == "__main__":
    unittest.main()
