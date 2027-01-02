from math import log, pi
from unittest import TestCase

import numpy as np
from passage import pocket_motion
from pocket_plate import plate, step


class TestAnnularPlate(TestCase):
    def test_homogeneous_and_uniform_solution_transport(self):
        # The four independent homogeneous terms, plus a uniform load term.
        def field(x):
            return (
                1 + 2 * log(x) + 3 * x**2 + 4 * x**2 * log(x) + 5 * x**4,
                2 / x + 6 * x + 4 * x * (1 + 2 * log(x)) + 20 * x**3,
                12 + 16 * (1 + log(x)) + 80 * x**2,
                16 + 160 * x**2,
            )

        np.testing.assert_allclose(
            step(7.3, 11.2, field(7.3), 320), field(11.2), rtol=1e-12
        )

    def test_uniform_load_disk_limit(self):
        # The clamped and supported circular plate limits as eye radius -> 0.
        a, b, E, nu, t, p = 0.0001, 17, 70000, 0.3, 0.4, 0.002
        D = E * t**3 / (12 * (1 - nu**2))
        for fixed in (True, False):
            center = p * b**4 / (64 * D)
            if not fixed:
                center *= (5 + nu) / (1 + nu)
            w, mr, _, force = plate([a, b], [p * 1e6], E / 1e3, t, nu, fixed)
            self.assertAlmostEqual(w[0] / center, 1, 7)
            self.assertEqual(w[1], 0)
            self.assertAlmostEqual(force, pi * (b**2 - a**2) * p)
            self.assertAlmostEqual(mr[0], 0, 8)
            self.assertAlmostEqual(mr[1], p * b**2 / 8 if fixed else 0, 8)

    def test_invariance_and_sign(self):
        w, mr, mt, f = plate([7, 11, 17], [700, 2000], 20)
        q, r, h, g = plate([7, 9, 11, 14, 17], [-700, -700, -2000, -2000], 70)
        np.testing.assert_allclose(w, -q[::2] * (70 / 20), atol=1e-12)
        np.testing.assert_allclose(mr, -r[::2], atol=1e-12)
        np.testing.assert_allclose(mt, -h[::2], atol=1e-12)
        self.assertGreater(w[0], 0)
        self.assertAlmostEqual(f, -g)

    def test_static_profile_in_fluid(self):
        r = [0.1, 7, 12, 17, 19]
        z = [-1.6, -1, -0.4, -0.2, 0, 0.1, 0.2, 0.23, 1.0]
        w = pocket_motion(r, z, 0.2, 1.2, [[7, 0.06], [17, 0]])[:, 0]
        np.testing.assert_allclose(
            w[1], [0, 0.03, 0.06, 0.06, 0.06, 0.03, 0, 0, 0], atol=1e-10
        )
        np.testing.assert_allclose(w[2], 0.5 * w[1])
        np.testing.assert_allclose(w[3:], 0)
        with self.assertRaises(ValueError):
            pocket_motion(r, z, 0.2, 1.2, [[7, 0.06], [17, 0.05]])

    def test_invalid_input(self):
        for r, q in (([0, 17], [5]), ([7, 11], [1, 2]), ([7, 7], [5]), ([8], [])):
            with self.assertRaises(ValueError):
                plate(r, q)
