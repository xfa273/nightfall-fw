from unittest import TestCase

from turn_summary import audit, ring_summary


class TestTurnSummary(TestCase):
    def test_circulating_flow(self):
        rows = [
            {
                "r_mm": 7,
                "fraction": (i + 1) / 2,
                "out_L_min": v + 4,
                "return_L_min": v,
                "net_L_min": 4,
                "specified_L_min": 4,
            }
            for i, v in enumerate((3, 9))
        ]
        (s,) = ring_summary(rows, 2)
        self.assertEqual(s["out_L_min"], 10)
        self.assertEqual(s["return_L_min"], 6)
        self.assertEqual(s["std_return_L_min"], 3)
        self.assertEqual(s["max_abs_difference_L_min"], 0)
        with self.assertRaises(ValueError):
            list(ring_summary(rows[1:], 2))
        rows[0]["out_L_min"] = 2
        with self.assertRaises(ValueError):
            list(ring_summary(rows, 2))

    def test_retains_instantaneous_and_subsampled_torques(self):
        row = {
            "samples": 2,
            "shaft_mNm": 1,
            "receiver_mNm": 0.8,
            "inlet_L_min": -4,
            "outlet_L_min": 4,
            "inlet_flux_mNm": -0.05,
            "outlet_flux_mNm": 0.20,
            "storage_mNm": 0.04,
            "residual_pct": 1,
            "residual_mNm": 0.01,
        }
        h = [
            {**row, "fraction": (i + 1) / 2, "shaft_mNm": 0.75, "suction_Pa": 2300}
            for i in range(2)
        ]
        result = audit(row, h)
        self.assertEqual(result["shaft_mNm"], 1)
        self.assertEqual(result["sampled_shaft_mNm"], 0.75)
        with self.assertRaises(ValueError):
            audit({**row, "storage_mNm": -0.04}, h)
        with self.assertRaises(ValueError):
            audit({**row, "outlet_L_min": 4.1}, h)
