from unittest import TestCase

from hold_energy import benefit, ledger, point
from operating import Air, Curve
from winding import Motor


class TestHold(TestCase):
    def test_crossover(self):
        self.assertEqual(benefit(0.5, 0.25), ("after", 2))
        self.assertEqual(benefit(-0.5, -0.25), ("before", 2))
        self.assertEqual(benefit(-0.5, 0.10), ("always", None))
        self.assertEqual(benefit(0.2, -0.25), ("never", None))
        self.assertEqual(benefit(0, 0), ("never", None))
        self.assertEqual(benefit(0, 0.6), ("after", 0))
        with self.assertRaises(ValueError):
            benefit(float("nan"), 0.1)

    def test_consistent_direction(self):
        a = {"bus_J": 3, "copper_J": 1.5, "bus_W": 5, "copper_W": 2}
        b = {"bus_J": 4, "copper_J": 1.6, "bus_W": 4.5, "copper_W": 1.75}
        row = ledger(a, b)
        self.assertEqual(row["bus_saved_after_2s_J"], 0)
        self.assertAlmostEqual(row["copper_saved_after_0.5s_J"], 0.025)
        self.assertAlmostEqual(row["copper_break_even_s"], 0.4)
        self.assertAlmostEqual(row["bus_break_even_s"], 2)

    def test_acceleration_and_hold(self):
        c = Curve([Air(18000, 0, 500, 0.09, 0.18), Air(54000, 0, 3900, 0.65, 1.8)], 0.0)
        a, b = [
            point(c, Motor(), inertia, 100000, 1600, "fast", 60)
            for inertia in (1e-7, 2e-7)
        ]
        self.assertEqual(a["air_W"], 0)
        self.assertEqual(a["bus_W"], b["bus_W"])
        self.assertAlmostEqual(a["seconds"] * 2, b["seconds"])
        self.assertAlmostEqual(a["copper_J"] * 2, b["copper_J"])
        self.assertAlmostEqual(a["bus_J"] * 2, b["bus_J"])
