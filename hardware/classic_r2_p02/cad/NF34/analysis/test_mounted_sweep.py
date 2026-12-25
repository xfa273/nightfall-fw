import unittest

from mounted_sweep import RPM_K, calculator_nodes, operating_points, select_mount
from operating import Air, Curve


class MountedSweep(unittest.TestCase):
    def setUp(self):
        self.c = Curve(
            [
                Air(
                    n * 1000,
                    4.3 * n / 54,
                    3500 * (n / 54) ** 2,
                    0.6 * (n / 54) ** 2,
                    1.845 * (n / 54) ** 2,
                )
                for n in (18, 28, *RPM_K)
            ],
            0.9,
        )
        self.rows = [
            {
                "geometry": "C140",
                "support": "br07",
                "rpm": n * 1000,
                "stress_MPa": 10 * (n / 54) ** 2,
                "floor_mm": 0.30 - 0.05 * (n / 54) ** 2,
                "side_mm": 0.45 - 0.05 * (n / 54) ** 2,
                "top_to_pad_mm": 0.39,
                "down_N": 1.82 * (n / 54) ** 2,
            }
            for n in RPM_K
        ]

    def test_motion_and_air_are_separate(self):
        m = select_mount(self.rows, "C140", "br07")
        hi, lo, cap, medium = operating_points(self.c, m, 100000)
        self.assertEqual(hi["active"], "rms")
        self.assertAlmostEqual(hi["rms_A"], 0.95, places=6)
        self.assertLess(lo["pa"], cap["pa"])
        self.assertLess(cap["pa"], medium["pa"])
        self.assertAlmostEqual(cap["rpm"], 54000)
        self.assertAlmostEqual(cap["pa"], 3500)
        self.assertAlmostEqual(cap["loadline_N"], 1.845)
        self.assertAlmostEqual(cap["mount_N"], 1.82)
        self.assertAlmostEqual(cap["floor_mm"], 0.25)

    def test_nonmonotone_gap(self):
        self.rows[2]["floor_mm"] = 0.005
        m = select_mount(self.rows, "C140", "br07")
        for r in operating_points(self.c, m, 100000):
            self.assertEqual(r["active"], "floor_mm")
            self.assertAlmostEqual(r["floor_mm"], 0.10)
            self.assertLess(r["rpm"], 50000)
            self.assertGreater(r["rpm"], 43000)
        r = next(operating_points(self.c, m, 100000, reserve=0.5))
        self.assertIsNone(r["pa"])
        self.assertEqual(r["active"], "outside_screen")

    def test_calculator_supports(self):
        rows = []
        for r, n in zip(self.rows, RPM_K, strict=True):
            for tag in ("br07", "br04"):
                rows.append(
                    dict(
                        r,
                        support=tag,
                        load_case=f"NC140R{n}",
                        field=f"NLANC140R{n}h102n{10 * n}",
                        build_gap_mm=0.3,
                        load_L_min=4.27 * n / 54,
                    )
                )
        out = calculator_nodes(rows, ["C140", "U157"])
        self.assertEqual(out["C140"]["br07"][3]["stress_MPa"], 10.0)
        self.assertEqual(out["C140"]["br04"][4]["rpm"], 60000.0)
        with self.assertRaises(ValueError):
            calculator_nodes(rows[:-1], ["C140"])
        with self.assertRaises(ValueError):
            calculator_nodes(rows, ["U157"])
        finer = [
            {**row, "field": row["field"].replace("h102n", "h75n")} for row in rows
        ]
        self.assertEqual(calculator_nodes(finer, ["C140"], 75), out)
        for source, mesh in ((finer, 102), (rows, 75), (rows, 123)):
            with self.assertRaises(ValueError):
                calculator_nodes(source, ["C140"], mesh)
        rows[3]["field"] = "unrelated"
        with self.assertRaises(ValueError):
            calculator_nodes(rows, ["C140"])

    def test_need_seven(self):
        with self.assertRaises(ValueError):
            select_mount(self.rows[:-1], "C140", "br07")
        with self.assertRaises(ValueError):
            select_mount(self.rows + [self.rows[0]], "C140", "br07")
