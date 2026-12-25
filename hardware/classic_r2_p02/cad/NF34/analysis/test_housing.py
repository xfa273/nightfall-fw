import unittest

from housing import compare, configurations, extended, validate


class HousingPairs(unittest.TestCase):
    def setUp(self):
        self.ref = {
            "q": 4.27,
            "rpm": 54000,
            "n": 14,
            "nominal_key": "U157",
            "gap": 0.24,
            "assembly_gap": 0.30,
            "roof": 0.99,
            "hub_top": 6.14,
            "sleeve": [16.22, 16.9, 1.32],
            "sleeve_solid": False,
        }
        self.on = {**self.ref, "sleeve_solid": True}
        self.row = {
            "case": "Off",
            "rpm": 54000,
            "flow_L_min": 4.27,
            "torque_mNm": 0.48,
            "axial_N": -1.5,
            "suction_Pa": 3100,
            "vanes": 14,
            "periodic_multiplier": 14,
        }

    def test_matched_slot(self):
        r = compare(
            "sleeve",
            self.ref,
            self.on,
            self.row,
            {**self.row, "case": "On", "suction_Pa": 3131},
        )
        self.assertAlmostEqual(r["change_pct_Pa"], 1)
        self.assertEqual(r["change_pct_mNm"], 0)
        self.assertEqual(r["change_pct_copper_W"], 0)
        self.assertEqual(r["sleeve_height_mm"], 1.32)
        for diff in [
            {"sleeve": [16.22, 16.90, 4.32]},
            {"sleeve_solid": False},
            {"rpm": 50000},
        ]:
            with self.assertRaises(ValueError):
                validate("sleeve", self.ref, {**self.on, **diff})

    def test_long_window(self):
        flow, inputs, rows, turns = {}, {}, {}, {}
        for name, spec in (("Off", self.ref), ("On", self.on)):
            key = "More" + name
            flow[name] = dict(spec, sleeve=[16.22, 16.9, 4.32])
            inputs[key] = {
                "source": name,
                "spr": 1260,
                "revs": 16,
                "time_scheme": "backward",
            }
            rows[key] = dict(self.row, case=key)
            turns[key] = [dict(rows[key], rev=i, samples=252) for i in range(1, 17)]
        for i in range(12):
            turns["MoreOn"][i]["suction_Pa"] = 2800 if i >= 8 else 2200
        args = (flow, inputs, rows, turns, "Off", "On")
        r = extended(*args)
        self.assertEqual(r["base_Pa"], 3100)
        self.assertEqual(r["test_Pa"], 2950)
        self.assertEqual(r["test_min_suction_Pa"], 2800)
        self.assertEqual(r["test_max_suction_Pa"], 3100)
        self.assertAlmostEqual(r["test_drift_pct_suction_Pa"], 100 * (3100 / 2800 - 1))
        self.assertEqual(r["change_pct_copper_W"], 0)
        inputs["MoreOn"]["revs"] = 4
        with self.assertRaises(ValueError):
            extended(*args)
        inputs["MoreOn"]["revs"] = 16
        turns["MoreOn"][-1]["suction_Pa"] = 2600
        with self.assertRaises(ArithmeticError):
            extended(*args)

    def test_whole_wheel_and_sector(self):
        whole = {**self.ref, "mount": True, "mpi_ranks": 4, "annulus": True}
        with self.assertRaises(ValueError):
            compare("full", self.ref, whole, self.row, self.row)
        fullrow = {**self.row, "periodic_multiplier": 1, "case": "Whole"}
        self.assertEqual(
            compare("full", self.ref, whole, self.row, fullrow)["change_pct_Pa"], 0
        )

    def test_translation(self):
        b = self.ref.copy()
        for k in ("assembly_gap", "gap", "hub_top", "roof"):
            b[k] += 0.04
        validate("gap", self.ref, b)
        with self.assertRaises(ValueError):
            validate("gap", self.ref, {**b, "roof": b["roof"] + 0.01})
        ids = list(configurations(["C140", "M150"]))
        self.assertEqual(len(ids), 13)
        self.assertEqual(len({s[2] for s in ids}), len(ids))
