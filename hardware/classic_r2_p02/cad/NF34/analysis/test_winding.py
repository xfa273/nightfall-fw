"""Unit checks for the DC motor model; no controller or test equipment needed."""

import unittest
from math import exp, isclose, sqrt

from scipy.integrate import quad

from winding import Motor, at_speed, cycle, equilibrium, reachable, under_limit


class CheckCurrent(unittest.TestCase):
    def test_dc_and_blocked(self):
        m = Motor()
        for rpm in (0, 30000, 70000):
            on = cycle(m, rpm, 100000, 1.0)
            dc = (m.bus_V - m.bemf(rpm)) / (m.resistance + m.leads_ohm + m.switch_ohm)
            for x in (on.peak_A, on.mean_A, on.rms_A, on.source_A, on.valley_A):
                self.assertAlmostEqual(x, dc)
            self.assertAlmostEqual(cycle(m, rpm, 100000, 0).rms_A, 0)

    def test_numeric(self):
        # Iterate whole cycles to settle, then independently quadrature the two
        # waveforms without using either the closed-form valley or the cutoff time.
        modes = set()
        for L in (5, 20, 50):
            for hz in (1e6 / 1001, 20000, 50000, 100000):
                for rpm in (0, 30000, 55000):
                    for duty in (0.12, 0.5, 0.9):
                        modes.add(self.compare_case(L, hz, rpm, duty))
        self.assertEqual(modes, {True, False})

    def compare_case(self, L, hz, rpm, duty):
        m = Motor(inductance_uH=L, brush_V=0.07)
        e = m.bemf(rpm) + m.brush_V
        r = m.resistance + m.leads_ohm
        rs = r + m.switch_ohm
        a, b = (m.bus_V - e) / rs, -(m.diode_V + e) / r

        def on(t):
            return a + (i - a) * exp(-t * rs * 1e6 / L / hz)

        def off(t):
            return max(0, b + (on(duty) - b) * exp(-t * r * 1e6 / L / hz))

        def waveform(t):
            return on(t) if t < duty else off(t - duty)

        i = 0
        for _ in range(100):
            i = off(1 - duty)
        pv = cycle(m, rpm, hz, duty)
        self.assertAlmostEqual(i, pv.valley_A, places=9)
        self.assertAlmostEqual(on(duty), pv.peak_A, places=9)
        # Resolve even a short diode conduction interval after turn-off.
        corners = [
            duty,
            *(duty + (1 - duty) * 10**-j for j in range(1, 6)),
        ]
        avg = quad(waveform, 0, 1, points=corners)[0]
        ms = quad(lambda t: waveform(t) ** 2, 0, 1, points=corners)[0]
        self.assertAlmostEqual(avg, pv.mean_A, delta=1e-6)
        self.assertAlmostEqual(sqrt(ms), pv.rms_A, delta=1e-6)
        self.assertAlmostEqual(pv.power_balance(m, rpm), 0, places=9)
        return pv.valley_A > 0

    def test_limits(self):
        def load(n):
            return 0.8 * (n / 55000) ** 1.87

        for hz in (1e6 / 1001, 20000, 50000, 100000):
            for m in (Motor(), Motor(bus_V=10.5, resistance=4.1), Motor(bus_V=12.6)):
                self.assertIsNone(at_speed(m, hz, 110000, load(110000)))
                for cap in (30000, 90000):
                    rpm, x = reachable(m, hz, load, 0.95, cap)
                    self.assertLessEqual(x.rms_A, 0.950000001)
                    self.assertLessEqual(rpm, cap)
                    self.assertTrue(
                        rpm == cap or isclose(x.rms_A, 0.95) or isclose(x.duty, 1)
                    )
                    y, _ = equilibrium(m, hz, load, x.duty)
                    self.assertAlmostEqual(rpm, y, places=4)
                    start = under_limit(m, hz, 0, 0.95)
                    self.assertAlmostEqual(start.rms_A, 0.95)


if __name__ == "__main__":
    unittest.main()
