"""Synthetic signals only; no access to the board."""

import unittest

import numpy as np
from identify import identify


def trace(v, n, drop=0):
    t = np.arange(501) * 50.0e-9
    steady = (v - drop - n * np.pi / 30000 * 1.09) / 3.3
    start = 0.35 if v > 0 else 1.18
    i = steady + (start - steady) * np.exp(-t * 3.3 / (20e-6))
    return t, np.full_like(t, v), np.maximum(i, 0), np.full_like(t, n)


class Fit(unittest.TestCase):
    def test_waveforms(self):
        for brush in (0, 0.12):
            x = [
                trace(v, n, brush)
                for v in (-0.4, 11.1)
                for n in (18000.0, 36000.0, 53000.0)
            ]
            p = identify(x, brush=brush > 0)
            self.assertAlmostEqual(p["k"], 1.09, places=5)
            self.assertAlmostEqual(p["resistance"], 3.3, places=5)
            self.assertAlmostEqual(p["inductance_uH"], 20.0, places=3)
            self.assertAlmostEqual(p["brush_V"], brush, places=5)
            self.assertLess(p["residual_rms_V"], 0.0001)

    def test_singular(self):
        with self.assertRaises(ValueError):
            identify([trace(11.1, 32000)], brush=True)
        with self.assertRaises(ValueError):
            identify([trace(11.0, 0)])


if __name__ == "__main__":
    unittest.main()
