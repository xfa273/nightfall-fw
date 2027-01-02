import math
import unittest

from electrical import REFERENCE_PA
from operating import Air, flow, system_point
from skirt import Skirt, crosscheck, demand, intersect


def samples(f):
    return [
        Air(f * 50000, q * f, p * f**2, torque * f**2, 1.2 * f**2)
        for q, p, torque in [(0, 3500, 0.43), (4, 3000, 0.53), (12, 2300, 0.66)]
    ]


class TestSkirt(unittest.TestCase):
    def test_recovers_nominal(self):
        data = samples(1)
        for area in [0, 0.2, 0.9, 1.5]:
            a, b = system_point(data, area), intersect(data, area, 0.5)
            for field in ("q", "pa", "torque", "thrust"):
                self.assertAlmostEqual(getattr(a, field), getattr(b, field))

    def test_demand(self):
        for e in [0.5, 0.75, 1]:
            self.assertAlmostEqual(
                demand(0.9, e, REFERENCE_PA), flow(0.9, REFERENCE_PA)
            )
        self.assertAlmostEqual(
            demand(0.9, 1, 2 * REFERENCE_PA), 2 * flow(0.9, REFERENCE_PA)
        )
        self.assertAlmostEqual(
            demand(0.9, 0.5, 2 * REFERENCE_PA), math.sqrt(2) * flow(0.9, REFERENCE_PA)
        )
        self.assertLess(
            intersect(samples(1), 0.9, 1).pa, intersect(samples(1), 0.9, 0.5).pa
        )
        with self.assertRaises(ValueError):
            demand(0.9, 1.1, 3)
        with self.assertRaises(ValueError):
            intersect(samples(1), 10, 1)

    def test_curve(self):
        c = Skirt([samples(0.7), samples(1)], 0.9, 0.75)
        self.assertAlmostEqual(c(40000).q, demand(0.9, 0.75, c(40000).pa))
        with self.assertRaises(ValueError):
            c(60000)

    def test_cross_check(self):
        a = intersect(samples(1), 0.9, 0.5)
        b = Air(50000, round(a.q, 5), a.pa * 1.01, a.torque * 0.9, 1.25)
        r = crosscheck(a, b, 0.9)
        self.assertAlmostEqual(r["change_Pa_pct"], 1)
        self.assertAlmostEqual(r["change_mNm_pct"], -10)
        self.assertLess(r["change_rms_A_100000"], 0)
        self.assertLess(r["Q_residual_L_min"], 0)
        with self.assertRaises(ValueError):
            crosscheck(a, b, 1.0)
        with self.assertRaises(ValueError):
            crosscheck(a, Air(50000, a.q + 0.1, a.pa, 0.5, 1.2), 0.9)
