import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from electrical import calculator, read_map
from selection import SPEEDS
from study import alternatives, check_candidate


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
            ("sleeve", [16.22, 16.90, 1.32]),
            ("diffuser", [15.4, 16.72, 1.1]),
            ("hood", [7, 15.9, 0.78]),
            ("shield", 0.82),
            ("rim_solid", False),
            ("tip_extension", 0.06),
            ("nominal_key", "M150"),
        ):
            with self.subTest(field=field), self.assertRaises(ValueError):
                check_candidate({**self.c, field: value}, self.meta)

    def test_open_defaults(self):
        c = {
            k: v
            for k, v in self.c.items()
            if k not in ("inset", "corner_round", "rim_depth")
        }
        c.update(R=16.27, nominal_key="D0T68")
        meta = {
            "design": "D0T68",
            "dimensions_mm": dict(
                self.d, inset=0.28, rim_corner=0, nose=0.6, knee=0.38, bevel=0.2
            ),
        }
        check_candidate(c, meta)
        for attr in ("nose_depth", "inset", "bevel", "knee"):
            with self.subTest(attr=attr), self.assertRaises(ValueError):
                check_candidate({**c, attr: 0.77}, meta)

    def test_pair_air_map_inertia(self):
        key = "U147"
        meta = dict(
            self.meta,
            design=key,
            nominal_bore_mm=0.97,
            polar_kg_m2=1.024e-7,
            vane_count=14,
            diameter_mm=29.4,
        )
        meta["dimensions_mm"]["radius"] = 14.7
        specs = {}
        mrf = {}
        ale = {}
        for n in SPEEDS + (80,):
            for band, q in zip("ZRH", (0.0, 4.27, 14.8), strict=True):
                label = f"N{key}{band}{n}"
                specs[label] = {**self.c, "R": 14.05, "nominal_key": key}
                mrf[label] = {
                    "rpm": n * 1000,
                    "flow_L_min": q * n / 54,
                    "suction_Pa": 3000 * (n / 54) ** 2,
                    "torque_mNm": 0.44 * (n / 54) ** 1.8,
                    "axial_N": -((n / 54) ** 2),
                    "vanes": 14,
                    "periodic_multiplier": 14,
                }
                ale[label] = dict(mrf[label], suction_Pa=2900 * (n / 54) ** 2)
        with TemporaryDirectory() as d:
            top = Path(d)
            path = top / "Comparison/Rotors/U147.json"
            path.parent.mkdir(parents=True)
            self.assertEqual(alternatives(top, specs, mrf, ale), {})
            path.write_text(json.dumps(meta))
            pack = alternatives(top, specs, mrf, ale)[key]
            self.assertAlmostEqual(pack["inertia"], meta["polar_kg_m2"])
            self.assertAlmostEqual(pack["height"], 0.75)
            self.assertAlmostEqual(pack["sweep"], 14.0)
            self.assertTrue(pack["ring"])
            self.assertEqual(pack["maps"]["moving"][-1][0][0], 80000)
            self.assertEqual(pack["maps"]["moving"][5][0][2], 2900)
            self.assertEqual(pack["maps"]["mrf"][5][0][2], 3000)
            self.assertEqual(pack["maps"]["moving"][5][0][4], 1.0)
            for field, v in (
                ("diameter_mm", 33.1),
                ("nominal_bore_mm", 1.0),
                ("polar_kg_m2", 0),
                ("design", "U157"),
                ("vane_count", 10),
            ):
                path.write_text(json.dumps({**meta, field: v}))
                with self.assertRaises(ValueError):
                    alternatives(top, specs, mrf, ale)
            path.write_text(json.dumps(meta))
            with self.assertRaises(ValueError):
                alternatives(
                    top, specs, mrf, {k: v for k, v in ale.items() if v["rpm"] < 80000}
                )
            specs["NU147R54"]["R"] = 15.9
            with self.assertRaises(ValueError):
                alternatives(top, specs, mrf, ale)

    def test_rotor_name_is_separate_from_controls(self):
        with TemporaryDirectory() as d:
            fan = Path(d) / "fan_map.csv"
            out = Path(d) / "motor.html"
            fan.write_text(
                "rpm,flow_L_min,suction_Pa,torque_mNm,axial_N\n"
                + "".join(
                    f"{rpm},{flow},1500,0.25,-0.8\n"
                    for rpm in (18000, 73000)
                    for flow in (0, 4.27, 14.8)
                )
            )
            calculator(fan, out, part="NF34C", open_rotor=Path(d))
            page = out.read_text()
            self.assertIn("<title>NF34C ", page)
            self.assertNotIn("__NAME__", page)
            self.assertNotIn("__FINE_GEOMETRY__", page)
            self.assertIn('id="meshSize"', page)
            self.assertIn('id="kpa"', page)
            self.assertIn('id="bearing"', page)
            self.assertAlmostEqual(read_map(fan)[-1][1][4], 0.8)
            with self.assertRaises(ValueError):
                calculator(
                    fan,
                    out,
                    part="NF34C",
                    mechanics={"C140": {}},
                    fine_mechanics={"U147": {}},
                )
            self.assertIn("NF34C-Design.pdf", page)
            self.assertIn("比較元の NF34P", page)
            self.assertNotIn("比較元の NF34C", page)
            self.assertNotIn("__SELECTION_PAGE__", page)
            calculator(fan, out, part="NF34P")
            self.assertIn('href="NF34P-Drawing.pdf"', out.read_text())
            self.assertNotIn('href="NF34P-Design.pdf"', out.read_text())

    def test_friction_model_requires_positive_downward_load(self):
        with TemporaryDirectory() as d:
            fan = Path(d) / "fan_map.csv"
            for force in (0, 0.1, float("nan"), -float("inf")):
                fan.write_text(
                    "rpm,flow_L_min,suction_Pa,torque_mNm,axial_N\n"
                    f"18000,0,1000,0.3,{force}\n"
                )
                with self.assertRaisesRegex(ValueError, "axial"):
                    read_map(fan)

    def test_no_rim(self):
        self.meta["design"] = "M150"
        self.d["rim_corner"] = 0
        self.c["nominal_key"] = "M150"
        with self.assertRaises(ValueError):
            check_candidate(self.c, self.meta)
        del self.c["rim_depth"], self.c["corner_round"]
        check_candidate(self.c, self.meta)
