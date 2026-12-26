import math
import unittest
from dataclasses import replace

from carrier import pulse, simulate
from electrical import HZ
from operating import Air, Curve
from slew import common_prefix, evaluate, extrema, frozen_rest
from winding import Motor


class Slew(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.c = Curve(
            [
                Air(18000, 1.4, 390, 0.09, 0.21),
                Air(32000, 2.5, 1240, 0.24, 0.63),
                Air(50000, 4, 3025, 0.53, 1.60),
                Air(54000, 4.3, 3530, 0.60, 1.82),
                Air(67000, 5.2, 5430, 0.88, 2.82),
                Air(73000, 5.8, 6420, 1.04, 3.41),
            ],
            0.9,
        )
        self.J = 1.47e-7

    def test_prefix(self):
        for full in (1200, 2400, 4800):
            pairs = list(common_prefix(full))
            self.assertEqual(len(dict(pairs)), 100)
            self.assertEqual(pairs[0], (10 * math.ceil(full / 1000), 10))
            self.assertEqual(pairs[-1], (full, 1000))
        with self.assertRaises(ValueError):
            list(common_prefix(1234))
        with self.assertRaises(ValueError):
            list(common_prefix(900))

    def test_hold_bound(self):
        m = replace(self.m, inductance_uH=50)
        for f in (HZ[0], 20000, 200000):
            for initial in (0.0, 0.1, 1.2, 3.0):
                for d in (0.0, 0.2, 0.75, 1.0):
                    bound = frozen_rest(m, 32000, f, d, initial)
                    vals = []
                    i = initial
                    for _ in range(200):
                        p = pulse(m, 32000, 1 / f, d, i)
                        i = p.end_A
                        vals.append(math.sqrt(p.square_A2s * f))
                    self.assertAlmostEqual(max(vals), bound, places=10)

    def test_online_vs_bound(self):
        for f, command in ((HZ[0], 340), (20000, 420)):
            rows = list(evaluate(self.c, self.m, f, self.J, 1200))
            r = next(r for r in rows if r["requested_pct"] * 10 == command)
            q, h = simulate(self.c, self.m, f, command, self.J)
            a = next(r for r in h if r["after_ramp_ms"] == 0)
            self.assertEqual(r["time_to_final_command_ms"], a["tick_ms"])
            self.assertAlmostEqual(r["rpm_at_command"], a["rpm"], places=8)
            self.assertAlmostEqual(r["steady_rms_A"], q["steady_rms_A"], places=8)
            self.assertLessEqual(q["max_period_rms_A"], r["max_bound_A"] + 1e-10)
            self.assertLess(r["max_bound_A"] - q["max_period_rms_A"], 0.01)
            self.assertGreaterEqual(
                min(z["max_bound_A"] - z["steady_rms_A"] for z in rows), -1e-8
            )
            self.assertIsNone(extrema(rows, 0.1))
            self.assertEqual(
                extrema(rows, r["max_bound_A"])["requested_pct"], r["requested_pct"]
            )
            self.assertTrue(all(z["steady_rpm"] <= self.c.speeds[-1] for z in rows))
