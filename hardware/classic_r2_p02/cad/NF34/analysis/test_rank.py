"""Independent checks of heating, equal-suction and speed-cap comparisons."""

import unittest

import numpy as np
from operating import Air, Curve, best, flow, ramp
from ranking import make_curve, pressure_targets, screening
from robust import evaluate
from runup import choose, integrate
from winding import Motor, cycle, under_limit


class TestCompare(unittest.TestCase):
    def setUp(self):
        self.motor = Motor()
        self.curve = Curve(
            [
                Air(54000 * f, 4.0 * f, 3600 * f**2, 0.65 * f**2, 1.9 * f**2)
                for f in (0.33, 0.70, 1.0, 1.35)
            ],
            0.9,
        )

    def test_leak_intersection(self):
        groups = [
            [
                Air(
                    50000 * f,
                    q * f,
                    (3400 - q * 15) * f**2,
                    (0.52 + q / 80) * f**2,
                    f**2,
                )
                for q in (0, 4, 14)
            ]
            for f in (0.50, 1.0, 1.40)
        ]
        for area in (0.2, 0.9, 2.5):
            c = make_curve(groups, area)
            for s in (28000, 43000, 68000):
                a = c(s)
                self.assertAlmostEqual(a.q, flow(area, a.pa))
                f = s / 50000
                self.assertAlmostEqual(a.pa, (3400 - a.q / f * 15) * f**2, places=6)
        pts = list(pressure_targets(c, self.motor, 100000, 9))
        self.assertGreaterEqual(len(pts), 5)
        for p in pts:
            self.assertAlmostEqual(p["pa"], p["target_Pa"], places=6)

    def test_common_pressure(self):
        curves = [
            self.curve,
            Curve(
                [
                    Air(s.rpm, s.q * 0.5, s.pa * 0.92, s.torque * 1.04, s.thrust)
                    for s in self.curve.knots
                ],
                0.45,
            ),
        ]
        results = list(
            evaluate(curves, 9.0, 100000, 30, voltages=(11.1, 12.6), coils=(5.0, 20.0))
        )
        self.assertEqual(len(results), 3)
        for seq, summary in results:
            self.assertEqual(summary["cases"], 8)
            self.assertAlmostEqual(
                summary["common_Pa"], min(r["limit_Pa"] for r in seq)
            )
            self.assertLess(summary["rpm_min"], summary["rpm_max"])
            self.assertLessEqual(summary["max_A_at_common"], 0.950001)
            if summary["screen"] == "fixed_50k":
                self.assertLessEqual(summary["rpm_max"], 50000.01)

    def test_cap_and_start(self):
        for hz in (999, 100000):
            a = self.curve
            for d in screening(a, self.motor, hz, 0.95, 9.0):
                cap = d["cap_rpm"]
                v = best(a, self.motor, hz, 0.95, cap, bins=500)
                self.assertAlmostEqual(v["rpm"], d["rpm"], places=5)
                self.assertAlmostEqual(v["pa"], d["pa"], places=5)
                self.assertLessEqual(d["rms_A"], 0.9500001)

    def test_optimum_includes_cap(self):
        m = self.motor
        for hz in (999, 25000, 100000, 200000):
            for n in (0, 17500, 39000):
                load = self.curve.torque(n)
                p = choose(m, hz, n, load, 0.95, 0.3)
                allowed = under_limit(m, hz, n, 0.95)
                idle = m.drag_A + load / m.k

                def cost(a, idle=idle):
                    return (
                        (a.copper_W + 0.3) / (a.mean_A - idle)
                        if a.mean_A > idle
                        else np.inf
                    )

                grid = (cycle(m, n, hz, d) for d in np.linspace(0, allowed.duty, 501))
                self.assertLessEqual(cost(p), min(map(cost, grid)) + 1e-8)
                self.assertLessEqual(p.rms_A, 0.9500001)

    def test_available_energy_and_time(self):
        args = (self.curve, self.motor, 100000.0, 0.95, 1.29e-7, 50000.0)
        fast = ramp(*args, steps=48)
        cool = integrate(*args, 0.0, steps=48)
        slow = integrate(*args, 1.0, steps=48)
        self.assertLess(cool["copper_J"], slow["copper_J"])
        self.assertLess(slow["copper_J"], fast["copper_J"])
        self.assertGreater(cool["seconds"], slow["seconds"])
        self.assertGreater(slow["seconds"], fast["seconds"])
        self.assertGreater(cool["bus_J"], cool["copper_J"] + fast["kinetic_J"])


if __name__ == "__main__":
    unittest.main()
