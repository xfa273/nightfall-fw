import unittest

from stress_grid import paired_limits, paired_peak


class TestGridPair(unittest.TestCase):
    def setUp(self):
        self.cfg = {}
        self.meta = {}
        for mesh in (75, 102):
            key = "ANC140R54h" + str(mesh)
            self.cfg[key] = {
                "load": "NC140R54.csv",
                "h": mesh / 1000,
                "geometry": {"n": 14},
            }
            self.meta["NL" + key + "n540"] = {
                "source": key,
                "load_N": 1.84,
                "rpm": 54000,
                "air_scale": 1,
                "modulus_GPa": 1,
                "interference_diametral_um": 0,
                "residual_N": 1e-9,
                "peak_MPa": 10.2 if mesh == 75 else 10,
                "p999_MPa": 8,
                "peak_hub_MPa": 7.1,
                "max_up_mm": 0.2,
                "radius_growth_mm": 0.05,
                "tets": 900000 if mesh == 75 else 400000,
            }
        self.args = (self.cfg, self.meta, "C140", 54)

    def test_rotor_and_load(self):
        result = paired_peak(*self.args)
        self.assertAlmostEqual(result["change_pct_peak_MPa"], 2.0)
        self.assertEqual(result["change_pct_max_up_mm"], 0)
        fine = "ANC140R54h75"
        self.cfg[fine]["geometry"]["n"] = 12
        with self.assertRaises(ValueError):
            paired_peak(*self.args)
        self.cfg[fine]["geometry"]["n"] = 14
        self.meta["NL" + fine + "n540"]["load_N"] = 1.92
        with self.assertRaises(ValueError):
            paired_peak(*self.args)

    def test_same_electrical_model(self):
        base = {
            "geometry": "C140",
            "support": "br07",
            "hz": 100000,
            "ceiling_A": 0.95,
            "reserve_mm": 0.1,
            "stress_cap_MPa": 10,
            "CdA_mm2": 0.9,
            "drive_reason": "voltage",
            "drive_rpm": 69769,
            "drive_Pa": 5870,
            "active": "stress_MPa",
            "rpm": 54000,
            "pa": 3500,
            "rms_A": 0.68,
            "stress_MPa": 10,
            "floor_mm": 0.22,
            "side_mm": 0.30,
            "top_to_pad_mm": 0.39,
        }
        fine = {**base, "pa": 3465, "rpm": 53729, "rms_A": 0.67}
        r = paired_limits(base, fine)
        self.assertAlmostEqual(r["change_pct_pa"], -1.0)
        for field, value in (
            ("drive_rpm", 70000),
            ("hz", 50000),
            ("support", "br04"),
            ("rpm", ""),
        ):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                paired_limits(base, {**fine, field: value})
