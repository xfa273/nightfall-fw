from math import nan, sqrt
from unittest import TestCase

from envelope import Support


def row(n, gap=0.25, peak=6.0, top=0.40, side=0.40):
    return {
        "rpm": n,
        "stress_MPa": peak,
        "side_mm": side,
        "floor_mm": gap,
        "down_N": n**2 * 1e-9,
        "top_to_pad_mm": top,
    }


class TestEnvelope(TestCase):
    def test_sampling(self):
        item = Support([row(40000, 0.1, 14), row(20000, 0.3, 5)])
        self.assertEqual(item(20000)["stress_MPa"], 5)
        self.assertEqual(item(40000)["floor_mm"], 0.1)
        self.assertAlmostEqual(item(sqrt(1e9))["floor_mm"], 0.2)
        self.assertAlmostEqual(item(sqrt(1e9))["stress_MPa"], 9.5)
        for n in (19999, 40001, nan):
            with self.assertRaises(ValueError):
                item(n)

    def test_exclude_nonphysical_rows(self):
        for r in ([], [row(1)], [row(1), row(1)], [row(1), row(2, gap=nan)]):
            with self.assertRaises(ValueError):
                Support(r)
        node = Support([row(1), row(2)])
        with self.assertRaises(ValueError):
            node.first_boundary(-0.1, 9)
        with self.assertRaises(ValueError):
            node.first_boundary(0.1, 0)

    def test_the_first_closed_gap_wins(self):
        item = Support([row(20000), row(40000, 0.05), row(60000, 0.22, 12)])
        self.assertEqual(item.first_boundary(0.3, None), (None, "floor_mm"))
        n, k = item.first_boundary(0.15, 10.0)
        self.assertEqual(k, "floor_mm")
        self.assertAlmostEqual(n, sqrt(1e9))
        self.assertEqual(item.first_boundary(0.05, None), (60000, "last_node"))

    def test_multiple_boundaries(self):
        item = Support([row(30000), row(60000, 0.1, 12, 0.0, -0.1)])
        n, k = item.first_boundary(0.1, 10.0)
        self.assertEqual(k, "side_mm")
        self.assertAlmostEqual(item(n)["side_mm"], 0.1)
        n, k = item.first_boundary(0.1, 7.0)
        self.assertEqual(k, "stress_MPa")
        self.assertAlmostEqual(item(n)["stress_MPa"], 7.0)
        self.assertEqual(item.first_boundary(0.1, 6.0), (30000, "stress_MPa"))
        self.assertEqual(item.first_boundary(0.1, 5.0), (None, "stress_MPa"))
