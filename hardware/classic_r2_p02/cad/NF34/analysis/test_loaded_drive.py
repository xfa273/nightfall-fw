import unittest
from dataclasses import replace

from axial_drag import WithBearing
from headroom import envelope
from loaded_drive import conditions
from operating import Air, Curve, best
from winding import Motor


class LoadedDrive(unittest.TestCase):
    def setUp(self):
        self.m = Motor()
        self.hz = 100000
        self.curve = Curve(
            [
                Air(
                    n * 1000,
                    4.27 * n / 54,
                    3530 * (n / 54) ** 2,
                    0.60 * (n / 54) ** 1.8,
                    1.82 * (n / 54) ** 2,
                )
                for n in (18, 28, 32, 43, 50, 54, 60, 67, 73)
            ],
            0.9,
        )
        self.caps = {102: (54170, "stress"), 75: (53580, "stress")}
        self.solve = envelope(self.m, self.hz)

    def at(self, c):
        return list(conditions(self.curve, self.caps, self.m, self.hz, c, self.solve))

    def test_most_restrictive_mesh(self):
        for c in (0, 0.025, 0.05):
            e, b = self.at(c)
            self.assertEqual(b["rpm"], 53580)
            self.assertEqual(b["reason"], "cap")
            self.assertAlmostEqual(b["pa"], self.curve(53580).pa)
            self.assertAlmostEqual(b["extra_mNm"], b["thrust_N"] * c)
            self.assertAlmostEqual(
                b["mean_A"], self.m.drag_A + (b["extra_mNm"] + b["aero_mNm"]) / self.m.k
            )
            self.assertLessEqual(b["rms_A"], 0.95)
            self.assertGreater(e["pa"], b["pa"])
        self.caps[102] = (52560, "floor")
        self.assertEqual(self.at(0.025)[1]["rpm"], 52560)

    def test_first_electrical_bound(self):
        last = float("inf")
        for c in (0, 0.025, 0.050, 0.100):
            e, b = self.at(c)
            direct = best(WithBearing(self.curve, c), self.m, self.hz, 0.95, bins=300)
            self.assertLessEqual(e["rpm"], direct["rpm"])
            self.assertGreaterEqual(e["upper_rpm"], direct["rpm"])
            self.assertLess(e["pa"], last)
            last = e["pa"]
            self.assertLessEqual(e["rms_A"], 0.95)
            self.assertLessEqual(b["rpm"], e["rpm"])

    def test_missing_and_invalid(self):
        e, b = list(
            conditions(
                self.curve,
                self.caps,
                self.m,
                self.hz,
                0.05,
                envelope(self.m, self.hz, 0.02),
                0.02,
            )
        )
        for row in (e, b):
            self.assertIsNone(row["pa"])
            self.assertIsNone(row["rms_A"])
            self.assertEqual(row["reason"], "below")
        self.curve.knots[2] = replace(self.curve.knots[2], thrust=0.01)
        with self.assertRaisesRegex(ValueError, "Nonmonotone"):
            self.at(0.05)
