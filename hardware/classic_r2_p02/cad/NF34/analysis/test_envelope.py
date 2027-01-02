from math import nan, sqrt
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch

from envelope import Support, study
from operating import Air, Curve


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
    def test_preserve_cases_below_the_first_flow_point(self):
        curve = Curve(
            [
                Air(18000, 1.4, 393, 0.096, 0.20),
                Air(32000, 2.5, 1220, 0.28, 0.65),
                Air(73000, 5.7, 6500, 1.22, 3.5),
            ],
            0.9,
        )
        mount = Support([row(32000), row(73000)])
        with (
            patch("envelope.Curve.read", return_value=curve),
            patch("envelope.mounts", return_value=[("fixed", mount)]),
            patch("envelope.HZ", (1e6 / 1001,)),
            patch("envelope.save"),
        ):
            results = study(Path("."))
        low = [q for q in results if q["limit_A"] == 0.6]
        self.assertEqual(len(low), 16)
        for q in low:
            self.assertEqual(q["active"], "below_flow_map")
            self.assertEqual(q["drive_active"], "below_flow_map")
            self.assertTrue(
                all(
                    q[x] is None
                    for x in ("drive_rpm", "drive_Pa", "pa", "rms_A", "duty")
                )
            )
        self.assertTrue(any(q["rpm"] is not None for q in results))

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
