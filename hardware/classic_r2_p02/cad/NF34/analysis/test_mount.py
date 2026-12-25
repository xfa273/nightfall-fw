"""Synthetic load and fit checks. Does not read CAD or touch a physical motor."""

import unittest
from math import pi

import numpy as np

from contact import contact_solution
from installed import hub_estimate, imbalance


class TestSupport(unittest.TestCase):
    def test_free_and_touching(self):
        C = np.array([[1.5, 0.7], [0.7, 1.0]]) * 1e-3
        force, gap = contact_solution(C, np.array([0.0, 0.03]) * 1e-3)
        np.testing.assert_allclose(force, 0)
        np.testing.assert_allclose(gap * 1e3, [0.0, 0.03])
        force, gap = contact_solution(C, np.array([-0.3, -0.1]) * 1e-3)
        np.testing.assert_allclose(force, [0.2, 0.0])
        np.testing.assert_allclose(gap * 1e3, [0.0, 0.04], atol=1e-14)

    def test_contact_count_can_decrease(self):
        # The deepest first contact must subsequently release.
        C = np.array([[5.0, 2.0], [2.0, 1.0]]) * 1e-3
        force, gap = contact_solution(C, np.array([-0.15, -0.1]) * 1e-3)
        np.testing.assert_allclose(force, [0.0, 0.1])
        np.testing.assert_allclose(gap * 1e3, [0.05, 0.0], atol=1e-14)

    def test_contact_random_known_solutions(self):
        rng = np.random.default_rng(97)
        for _ in range(12):
            a = rng.normal(size=(15, 15))
            C = (a.T @ a + 0.1 * np.eye(15)) * 1e-5
            mask = rng.random(15) < 0.5
            target = rng.uniform(0.001, 0.4, 15) * mask
            separation = rng.uniform(1e-6, 1e-4, 15) * ~mask
            force, gap = contact_solution(C, separation - C @ target)
            np.testing.assert_allclose(force, target, atol=1e-11)
            np.testing.assert_allclose(gap, separation, atol=1e-12)

    def test_hub_and_offset(self):
        self.assertEqual(hub_estimate(0)["elastic_hoop_MPa"], 0)
        self.assertAlmostEqual(hub_estimate(30)["hoop_strain_pct"], 30.0 / 9.7)
        self.assertAlmostEqual(imbalance(1.0, 60000, 1.0), 0.004 * pi**2)


if __name__ == "__main__":
    unittest.main()
