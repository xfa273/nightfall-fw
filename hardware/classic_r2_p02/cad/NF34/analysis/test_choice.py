"""A pressure tie should not conceal a difference in current or speed."""

import unittest

from choice import offer, possibilities, summary
from envelope import Support
from operating import Air, Curve, steady
from winding import Motor


def sample(p, t):
    return Curve(
        [
            Air(
                n * 1.0e3,
                4.27 * n / 54,
                p * (n / 54) ** 2,
                t * (n / 54) ** 2,
                1.8 * (n / 54) ** 2,
            )
            for n in (18, 28, 32, 43, 50, 54, 60, 67, 73)
        ],
        0.9,
    )


class Choice(unittest.TestCase):
    def setUp(self):
        self.a = sample(3500, 0.67)
        self.b = sample(3420, 0.52)
        self.curves = {"A": self.a, "B": self.b}
        self.hz = 100000
        self.fixed = {
            k: {"active": "speed", **steady(c, Motor(), self.hz, 50000)}
            for k, c in self.curves.items()
        }

    def test_common_goal(self):
        best, rows = summary(self.hz, 0.95, "fixed50k", self.fixed, self.curves, 0.95)
        self.assertEqual(best["maximum_geometry"], "A")
        self.assertEqual(best["min_loss_geometry"], "B")
        self.assertEqual(best["low_speed_geometry"], "A")
        self.assertGreater(best["reduced_copper_W"], best["min_loss_copper_W"])
        self.assertEqual(best["eligible"], 2)
        self.assertAlmostEqual(rows[0]["equal_pa"], rows[1]["equal_pa"])
        self.assertAlmostEqual(rows[0]["max_pa"] * 0.95, rows[1]["equal_pa"])

    def test_range(self):
        leader, offers = offer(self.fixed, self.curves, self.hz, 0.95, 0.99)
        self.assertEqual(leader, "A")
        self.assertEqual(list(offers), ["A"])
        leader, offers = offer(self.fixed, self.curves, self.hz, 0.95, 0.95, 50000)
        self.assertFalse(offers)
        with self.assertRaises(ArithmeticError):
            offer(self.fixed, self.curves, self.hz, 0.3, 0.95)
        with self.assertRaises(ValueError):
            offer(self.fixed, self.curves, self.hz, 0.95, 1)

    def test_first_limit(self):
        support = Support(
            [
                {
                    "rpm": n * 1000,
                    "stress_MPa": 10 * (n / 54) ** 2,
                    "floor_mm": 0.2,
                    "side_mm": 0.35,
                    "top_to_pad_mm": 0.33,
                    "down_N": 1.5,
                }
                for n in (32, 43, 50, 54, 60, 67, 73)
            ]
        )
        ops = dict(possibilities(self.b, {"br07": support}, self.hz, 0.95, 200))
        self.assertAlmostEqual(ops["br07_10"]["pa"], 3420)
        self.assertAlmostEqual(ops["fixed50k"]["rpm"], 50000)
        self.assertGreater(ops["electrical"]["rpm"], 54000)
        low = dict(possibilities(self.b, {"br07": support}, 999.0, 0.35, 200))
        self.assertIsNone(low["br07_10"])

    def test_missing(self):
        empty = {"A": None, "B": None}
        best, rows = summary(self.hz, 0.95, "fixed50k", empty, self.curves, 0.98)
        self.assertIsNone(best["maximum_pa"])
        self.assertEqual(best["eligible"], 0)
        self.assertTrue(all(r["active"] == "outside_screen" for r in rows))


if __name__ == "__main__":
    unittest.main()
