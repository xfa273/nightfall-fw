import unittest

from axial_drag import WithBearing, margin, on_path
from operating import Air, Curve, best, steady
from winding import Motor


class TestDrag(unittest.TestCase):
    def setUp(self):
        self.c = Curve(
            [
                Air(18000, 1.4, 370, 0.09, 0.20),
                Air(32000, 2.5, 1250, 0.24, 0.62),
                Air(50000, 4, 3025, 0.53, 1.60),
                Air(54000, 4.3, 3530, 0.60, 1.82),
                Air(67000, 5.2, 5430, 0.88, 2.82),
                Air(73000, 5.8, 6420, 1.04, 3.41),
            ],
            0.9,
        )
        self.m = Motor()

    def test_zero_and_load(self):
        hz = 100000
        self.assertEqual(
            best(self.c, self.m, hz, 0.95),
            best(WithBearing(self.c, 0), self.m, hz, 0.95),
        )
        a = WithBearing(self.c, 0.05)
        self.assertAlmostEqual(a(50000).torque, 0.61)
        self.assertLess(
            best(a, self.m, hz, 0.95)["pa"], best(self.c, self.m, hz, 0.95)["pa"]
        )
        p = steady(a, self.m, hz, 50000)
        self.assertAlmostEqual(p["mean_A"], self.m.drag_A + 0.61 / self.m.k)
        self.assertAlmostEqual(a.torque(0), 0)
        with self.assertRaises(ValueError):
            WithBearing(self.c, -0.1)

    def test_local_limit(self):
        for hz in (1000, 100000):
            a = margin(self.c, self.m, hz, 50000)
            self.assertGreater(a["local_length_mm"], 0)
            c = WithBearing(self.c, a["local_length_mm"])
            self.assertAlmostEqual(steady(c, self.m, hz, 50000)["rms_A"], 0.95, 8)
            p = on_path(self.c, self.m, hz, 50000, samples=32)
            self.assertLessEqual(p["path_length_mm"], a["local_length_mm"])

    def test_inaccessible(self):
        m = margin(self.c, self.m, 100000, 73000)
        self.assertLess(m["headroom_mNm"], 0)
        self.assertLess(
            on_path(self.c, self.m, 100000, 73000, samples=32)["path_length_mm"], 0
        )
