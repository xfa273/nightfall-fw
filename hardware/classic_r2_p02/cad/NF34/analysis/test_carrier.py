import unittest

from carrier import HZ, pulse, pwm_duty, ramp_update, simulate
from operating import Air, Curve
from winding import Motor, cycle


class TestCarrier(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.J = 1.469e-7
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

    def test_timer(self):
        cmd = dict(ramp_update(500))
        self.assertEqual((cmd[0], cmd[10], cmd[300], cmd[600]), (1, 9, 250, 500))
        self.assertEqual(list(ramp_update(645))[-2:], [(770, 642), (780, 645)])
        self.assertAlmostEqual(pwm_duty(HZ[0], 500), 500 / 1001)
        self.assertEqual(pwm_duty(200000, 1), 0)
        self.assertEqual(pwm_duty(200000, 699), 0.698)

    def test_matches_periodic_limit(self):
        for f in HZ:
            for duty in [0.0, 0.001, 0.2, 0.62, 0.8, 1.0]:
                for n in [0, 32000, 68000]:
                    v = cycle(self.m, n, f, duty)
                    x = pulse(self.m, n, 1 / f, duty, v.valley_A)
                    self.assertAlmostEqual(x.end_A, v.valley_A, places=10)
                    self.assertAlmostEqual(x.square_A2s * f, v.rms_A**2, places=10)
                    self.assertAlmostEqual(x.integral_As * f, v.mean_A, places=10)
                    self.assertAlmostEqual(x.source_As * f, v.source_A, places=10)

    def test_electrical_work(self):
        for f in [HZ[0], 100000, 200000]:
            for d in (0, 0.18, 0.74, 1.0):
                for initial in (0.0, 0.75, 2.0):
                    m = self.m
                    x = pulse(m, 50000, 1 / f, d, initial)
                    delta = 0.5 * m.inductance_uH * 1e-6 * (x.end_A**2 - initial**2)
                    work = x.source_As * m.bus_V - m.bemf(50000) * x.integral_As
                    self.assertAlmostEqual(work, x.dissipation_J + delta, places=13)
                    self.assertGreaterEqual(x.end_A, 0)
                    self.assertGreaterEqual(x.square_A2s + 1e-14, f * x.integral_As**2)

    def test_quadrature_against_carrier_integral(self):
        args = (self.c, self.m, HZ[0], 345, self.J)
        quick, _ = simulate(*args)
        resolved, history = simulate(*args, hold_ms=4200, refine=2)
        self.assertGreater(history[-1]["pa"], 0.99 * quick["steady_Pa"])
        for p in (90, 95):
            self.assertAlmostEqual(quick[f"t{p}_ms"], resolved[f"t{p}_ms"], delta=0.15)
            self.assertAlmostEqual(
                quick[f"copper_to_{p}_J"], resolved[f"copper_to_{p}_J"], delta=0.002
            )
        self.assertAlmostEqual(
            quick["max_period_rms_A"], resolved["max_period_rms_A"], delta=1e-5
        )
        self.assertLess(abs(quick["electrical_residual_J"]), 1e-4)
        self.assertGreater(quick["max_10ms_rms_A"], quick["steady_rms_A"])
        self.assertGreater(quick["periods_over_1A_ms"], 100)

    def test_inertia_matters(self):
        first, _ = simulate(self.c, self.m, 20000.0, 420, self.J)
        slow, _ = simulate(self.c, self.m, 20000.0, 420, self.J * 1.1)
        self.assertGreater(slow["t95_ms"], first["t95_ms"])
        self.assertEqual(slow["steady_rpm"], first["steady_rpm"])
        self.assertGreater(slow["max_period_rms_A"], first["max_period_rms_A"])
