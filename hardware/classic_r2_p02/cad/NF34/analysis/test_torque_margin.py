import unittest
from dataclasses import replace

from electrical import LIMIT
from torque_margin import local
from winding import Motor


class DirectMargin(unittest.TestCase):
    def test_threshold_and_change_of_thrust(self):
        m = Motor()
        x = local(m, 100000, 54000, 0.76, 1.8, 0)
        y = local(m, 100000, 54000, 0.76, 1.8, x["max_local_c_mm"])
        self.assertAlmostEqual(y["rms_A"], LIMIT, 8)
        self.assertAlmostEqual(y["margin_mNm"], 0)
        z = local(m, 100000, 54000, 0.76, 2, x["max_local_c_mm"])
        self.assertEqual(z["state"], "over")
        self.assertLess(z["margin_mNm"], 0)
        self.assertGreater(z["rms_A"], LIMIT)

    def test_fixed_speed_sensitivity(self):
        m = replace(Motor(), bus_V=12.6, inductance_uH=5)
        a = local(m, 200000, 54000, 0.692, 1.8, 0)
        b = local(m, 200000, 54000, 0.759, 1.8, 0)
        self.assertEqual(a["state"], "within")
        self.assertEqual(b["state"], "over")
        self.assertAlmostEqual(a["available_mNm"], b["available_mNm"])
        self.assertAlmostEqual(a["margin_mNm"] - b["margin_mNm"], 0.067)
        self.assertLess(b["max_local_c_mm"], 0)

    def test_voltage_limit_does_not_report_an_rms(self):
        z = local(replace(Motor(), bus_V=6.5), 100000, 54000, 0.75, 1.8, 0)
        self.assertEqual(z["state"], "voltage")
        self.assertIsNone(z["rms_A"])
        self.assertLess(z["margin_mNm"], 0)
        with self.assertRaises(ValueError):
            local(Motor(), 100000, 54000, 0.75, -1.8, 0)
