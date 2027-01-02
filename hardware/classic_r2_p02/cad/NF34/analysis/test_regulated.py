import unittest

from carrier import pwm_duty
from electrical import HZ
from operating import Air, Curve
from regulated import highest, regulate
from slew import frozen_rest
from winding import Motor


class Regulator(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.J = 1.47e-7
        self.c = Curve(
            [
                Air(54000 * s, 4.2 * s, 3500 * s * s, 0.60 * s**1.8, 1.84 * s * s)
                for s in (0.33, 0.5, 0.8, 1, 1.1, 1.25, 1.35)
            ],
            0.9,
        )

    def test_largest_period(self):
        for hz in (HZ[0], 50000, 100000, 200000):
            for n, ini in ((0, 0), (20000, 0.2), (50000, 0.1)):
                x = highest(self.m, n, hz, ini, 1000, 0.95)
                for r in (x, x + 1):
                    if r > 1000:
                        continue
                    peak = frozen_rest(self.m, n, hz, pwm_duty(hz, r), ini)
                    self.assertEqual(peak <= 0.95, r == x)
                self.assertEqual(highest(self.m, n, hz, ini, x - 5, 0.95), x - 5)

    def test_limits(self):
        a = regulate(self.c, self.m, 20000, self.J, 2500)
        self.assertEqual(a["status"], "reached")
        self.assertLessEqual(a["max_bound_A"], 0.95)
        self.assertGreater(a["max_bound_A"], 0.9)
        self.assertGreater(a["peak_bound_A"], a["max_bound_A"])
        self.assertGreater(a["t95_ms"], a["t90_ms"])
        self.assertLessEqual(a["steady_Pa"], 2500.0)
        self.assertLess(2500.0 - a["steady_Pa"], 20.0)
        self.assertLessEqual(
            a["copper_to_95_J"], 3.30 * 0.95**2 * a["t95_ms"] / 1000 + 0.00001
        )
        self.assertEqual(
            regulate(self.c, self.m, 20000, self.J, 2500, timeout_ms=20)["status"],
            "no_terminal_within_timeout",
        )
        self.assertTrue(
            regulate(self.c, self.m, 20000, self.J, 2500, limit=0.45)[
                "status"
            ].startswith("unreachable_")
        )

    def test_motor_and_timer(self):
        with self.assertRaises(ValueError):
            highest(self.m, 0, 20000, 0, 400, 0)
        with self.assertRaises(ValueError):
            regulate(self.c, self.m, 20000, -1, 2500)
