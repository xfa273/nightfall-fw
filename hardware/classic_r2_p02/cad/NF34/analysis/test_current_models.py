"""Checks of motor heat cases and order extraction with synthetic histories."""

import unittest
from dataclasses import replace

import numpy as np

from electrical import scenario
from pack_moving import harmonics
from tolerance import combinations, edges
from winding import Motor, cycle


class TestStudies(unittest.TestCase):
    def test_integer_shaft_orders(self):
        per = 252
        angle = 2 * np.pi * np.arange(1, 2 * per + 1) / per
        data = np.zeros((2 * per, 5))
        data[:, 0] = 3600 + 17 * np.cos(14 * angle + 0.33)
        data[:, 1] = 0.61 - 0.02 * np.sin(angle) + 0.004 * np.cos(3 * angle)
        data[:, 3] = 2 * np.sin(42 * angle)
        spectrum = list(harmonics(data, per, 54000))
        self.assertEqual(spectrum[13]["order"], 14)
        self.assertEqual(spectrum[13]["Hz"], 12600)
        self.assertAlmostEqual(spectrum[13]["pressure_Pa"], 17)
        self.assertAlmostEqual(sum(t["pressure_Pa"] for t in spectrum), 17)
        self.assertAlmostEqual(spectrum[0]["torque_mNm"], 0.02)
        self.assertAlmostEqual(spectrum[2]["torque_mNm"], 0.004)
        self.assertAlmostEqual(spectrum[41]["fx_N"], 2)
        with self.assertRaises(ValueError):
            list(harmonics(data[1:], per, 54000))

    def test_edges(self):
        m = replace(Motor(), inductance_uH=12.0)
        for hz in (999, 100000, 200000):
            x = cycle(m, 45000, hz, 0.7)
            pt = {**scenario(m), **x.report(m, 45000), "hz": hz}
            est = edges(pt, 0.30)
            self.assertAlmostEqual(est["Qgd_2p4nC_div_t_mA"], 8)
            self.assertAlmostEqual(est["both_edges_pct_period"], 60e-6 * hz)
            loss = 0.3e-6 * hz * 11.5 * (x.peak_A + x.valley_A) / 2
            self.assertAlmostEqual(est["estimated_edge_W"], loss)
            self.assertAlmostEqual(est["ideal_plus_edge_W"], x.source_A * 11.1 + loss)

    def test_scenarios(self):
        cases = list(combinations())
        self.assertEqual(len(cases), 216)
        self.assertEqual(len(cases), len(set(cases)))
        self.assertEqual({a for _, a in cases}, {0.2, 0.9, 1.5})


if __name__ == "__main__":
    unittest.main()
