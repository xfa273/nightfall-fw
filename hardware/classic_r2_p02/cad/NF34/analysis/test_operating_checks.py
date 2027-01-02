import csv
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

from electrical import AREA, LIMIT, REFERENCE_PA
from operating import Air, flow
from operating_checks import CARRIERS, compare, drive, manifest


class HoldOutTests(unittest.TestCase):
    def setUp(self):
        self.point = Air(49866, flow(AREA, 3000), 3000, 0.596, 1.56)

    def test_fixed_pressure_and_flow(self):
        d = compare(self.point, self.point)
        self.assertAlmostEqual(d["delta_Pa_pct"], 0)
        self.assertAlmostEqual(d["equivalent_CdA_mm2"], AREA)
        lower = replace(self.point, pa=2940, torque=0.61)
        r = compare(self.point, lower)
        self.assertAlmostEqual(r["delta_Pa_pct"], -2)
        self.assertLess(r["leak_minus_specified_L_min"], 0)
        self.assertGreater(r["equivalent_CdA_mm2"], AREA)
        self.assertGreater(r["delta_mNm_pct"], 0)

    def test_reject_changed_speed_flow_and_flipped_force(self):
        for edits in (
            {"rpm": 49867},
            {"q": self.point.q + 0.000001},
            {"thrust": -1},
            {"torque": -0.6},
        ):
            with self.assertRaises(ValueError):
                compare(self.point, replace(self.point, **edits))
        other = replace(self.point, q=self.point.q / 2)
        with self.assertRaises(ValueError):
            compare(other, other)

    def test_heat_is_based_on_motor_current(self):
        a = [drive(self.point, f) for f in CARRIERS]
        self.assertTrue(all(abs(x["mean_A"] - a[0]["mean_A"]) < 1e-8 for x in a))
        self.assertTrue(
            all(abs(x["copper_W"] - 3.3 * x["rms_A"] ** 2) < 1e-8 for x in a)
        )
        self.assertFalse(a[0]["within_steady_095"])
        self.assertTrue(a[3]["within_steady_095"])
        self.assertLess(a[-1]["copper_W"], a[0]["copper_W"])
        self.assertGreater(a[3]["rms_A"], a[3]["source_A"])

    def test_limit_must_be_the_same_as_the_checked_operating_speed(self):
        class TestMap:
            def speed_at(self, p):
                return {REFERENCE_PA: 32970.98, 3000: 49866.3}[p]

        with tempfile.TemporaryDirectory() as path:
            root = Path(path)

            def put(n):
                row = {
                    "geometry": "W011",
                    "screen": "br07_10_both",
                    "hz": 100000,
                    "extra_mm": 0,
                    "ceiling_A": LIMIT,
                    "CdA_mm2": AREA,
                    "rpm": n,
                }
                with (root / "loaded_drive.csv").open("w", newline="") as fp:
                    out = csv.DictWriter(fp, fieldnames=row)
                    out.writeheader()
                    out.writerow(row)

            put(56501.62)
            manifest(root, TestMap())
            put(56999)
            with self.assertRaises(ValueError):
                manifest(root, TestMap())
