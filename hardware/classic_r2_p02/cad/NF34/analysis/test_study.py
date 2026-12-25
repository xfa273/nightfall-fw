import unittest

from study import check_candidate


class TestStudy(unittest.TestCase):
    def setUp(self):
        self.d = {
            "n": 14,
            "radius": 16.55,
            "leading": 4.85,
            "lean": 14.0,
            "blade": 0.65,
            "disc": 0.65,
            "gap": 0.30,
            "roof": 1.05,
            "inset": 0.65,
            "foot": 0.60,
            "top": 6.20,
            "rim_corner": 0.72,
            "shoulder": [3.50, 3.00, 9.60, 12.80],
        }
        self.meta = {"design": "C140", "dimensions_mm": self.d}
        self.c = {
            "n": 14,
            "R": 15.90,
            "inset": 0.65,
            "root": 4.85,
            "lean": 14.0,
            "t": 0.65,
            "assembly_gap": 0.3,
            "disc_thickness": 0.65,
            "vane_fillet": 0.60,
            "shroud": 0,
            "nominal_key": "C140",
            "shoulder": self.d["shoulder"].copy(),
            "gap": 0.23,
            "roof": 0.98,
            "rim_depth": 0.75,
            "corner_round": 0.72,
            "hub_top": 6.13,
        }

    def test_geometry(self):
        check_candidate(self.c, self.meta)
        for field in (
            "rim_depth",
            "corner_round",
            "vane_fillet",
            "R",
            "lean",
            "n",
            "inset",
            "hub_top",
        ):
            with self.subTest(field=field), self.assertRaises(ValueError):
                check_candidate({**self.c, field: 0}, self.meta)
        for field, value in (
            ("annulus", True),
            ("rim_solid", False),
            ("tip_extension", 0.06),
            ("nominal_key", "M150"),
        ):
            with self.subTest(field=field), self.assertRaises(ValueError):
                check_candidate({**self.c, field: value}, self.meta)

    def test_no_rim(self):
        self.meta["design"] = "M150"
        self.d["rim_corner"] = 0
        self.c["nominal_key"] = "M150"
        with self.assertRaises(ValueError):
            check_candidate(self.c, self.meta)
        del self.c["rim_depth"], self.c["corner_round"]
        check_candidate(self.c, self.meta)
