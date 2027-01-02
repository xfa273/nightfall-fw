import unittest

from electrical import HZ
from fixed_start import by_command, scan, settings


class CommonCommand(unittest.TestCase):
    def data(self, u, pa, speed, peak, *, volts=11.1, current=0.5):
        return {
            "hz": 100000.0,
            "J_kg_m2": 1.3e-7,
            "full_ms": 1200,
            "requested_pct": u,
            "actual_duty": u / 100.0,
            "time_to_final_command_ms": 12 * u,
            "steady_Pa": pa,
            "steady_rpm": speed,
            "steady_rms_A": current,
            "steady_copper_W": 3.3 * current**2,
            "max_bound_A": peak,
            "L_uH": 20,
            "V": volts,
        }

    def test_start_overrides_steady(self):
        a = [
            self.data(40, 1307, 33000, 0.82),
            self.data(50, 1900, 39500, 0.91),
            self.data(60, 2630, 46500, 1.14),
        ]
        b = [
            self.data(40, 1140, 30600, 0.92, volts=10.5),
            self.data(50, 1700, 37300, 0.99, volts=10.5),
        ]
        single = next(scan([a], 10))
        joint = next(scan([a, b], 10))
        self.assertEqual(single["requested_pct"], 50)
        self.assertEqual(joint["requested_pct"], 40)
        self.assertEqual(joint["min_Pa"], 1140)
        self.assertEqual(joint["nominal_Pa"], 1307)
        self.assertEqual(joint["max_current_V"], 10.5)
        self.assertEqual(joint["max_period_bound_A"], 0.92)
        self.assertEqual(joint["settings"], 2)

    def test_no_unresolved_or_overmap(self):
        a = [
            self.data(20, None, 15000, 0.78),
            self.data(30, 705, 24500, 0.81),
            self.data(50, 1910, 39500, 0.87),
        ]
        b = [self.data(20, 500, 20700, 0.79), self.data(30, 750, 25000, 0.88)]
        self.assertEqual(len(list(by_command([a, b]))), 1)
        for r in scan([a, b], 10, 0.8):
            self.assertEqual(r["valid_commands"], 0)
            self.assertIsNone(r["nominal_Pa"])

    def test_check_speed_in_all_cases(self):
        a = [self.data(40, 1350, 33400, 0.78), self.data(60, 2640, 46400, 0.91)]
        b = [self.data(40, 1750, 38000, 0.82), self.data(60, 3500, 53500, 0.92)]
        e, cap, load = list(scan([a, b], 10))
        self.assertEqual(e["requested_pct"], 60)
        self.assertEqual(cap["requested_pct"], 40)
        self.assertEqual(load["requested_pct"], 60)
        self.assertEqual(list(scan([a, b], 16))[-1]["requested_pct"], 40)

    def test_plan_errors(self):
        r = self.data(50, 1970, 40000, 0.76)
        with self.assertRaises(ValueError):
            list(by_command([[r, r]]))
        with self.assertRaises(ValueError):
            list(by_command([[r], [dict(r, actual_duty=0.501)]]))
        with self.assertRaises(ValueError):
            list(by_command([[r], [dict(r, full_ms=4800)]]))
        self.assertEqual(len(list(settings(HZ[0]))), 1)
        self.assertEqual(len(set(settings(100000))), 6)
