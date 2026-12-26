"""Synthetic records. Require consistent motor RMS from both offline tools."""

import csv
import tempfile
import unittest
from math import sqrt
from pathlib import Path

from bench import OPTIONAL, PORTS, REQUIRED, reduce_recording
from winding_trace import audit


class BenchTest(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.p = Path(d.name) / "test.csv"

    def write(self, voltage, branch, amps, ts=(0, 0.2, 0.5, 0.6, 1.0)):
        with self.p.open("w", newline="") as fp:
            w = csv.writer(fp)
            w.writerow((*REQUIRED, *PORTS, *OPTIONAL))
            for t, u, b, i in zip(ts, voltage, branch, amps, strict=True):
                w.writerow([t, u, b, 40000, 1200, "", 1400, "", i, 400])

    def test_piecewise_linear_motor_signal_and_separate_bus_power(self):
        ts = (0, 0.2, 0.5, 0.6, 1.0)
        amps = [0, 0.4, 1, 0.8, 0]
        self.write([10] * 5, [0.4] * 5, amps, ts)
        d = reduce_recording(self.p)
        w, _ = audit(ts, amps, 1.0)
        self.assertAlmostEqual(d["motor_rms_A"], 1 / sqrt(3))
        self.assertAlmostEqual(d["motor_rms_A"], w["motor_rms_A"])
        self.assertAlmostEqual(d["motor_mean_A"], 0.5)
        self.assertEqual(d["motor_peak_sample_A"], 1)
        self.assertAlmostEqual(d["fan_supply_mean_W"], 4)
        self.assertAlmostEqual(d["mean_suction_Pa"], 1300)
        self.assertAlmostEqual(d["Pa_per_input_W"], 325)
        self.assertAlmostEqual(d["inferred_effective_area_cm2"], 400 * 98.0665 / 1300)

    def test_no_winding_and_instantaneous_product(self):
        self.write([8, 10, 12, 10, 8], [0.5, 0.4, 1 / 3, 0.4, 0.5], [""] * 5)
        d = reduce_recording(self.p, 0.2, 0.6)
        self.assertNotIn("motor_rms_A", d)
        self.assertEqual(d["samples"], 3)
        self.assertAlmostEqual(d["fan_supply_mean_W"], 4)
        self.assertAlmostEqual(d["interval_energy_J"], 1.6)

    def test_incomplete_signal_and_duplicate_time_rejected(self):
        self.write([10] * 5, [0.4] * 5, [0, 0.2, "", 0.4, 0])
        with self.assertRaises(ValueError):
            reduce_recording(self.p)
        self.write([10] * 5, [0.4] * 5, [""] * 5, ts=(0, 0.1, 0.2, 0.2, 0.4))
        with self.assertRaises(ValueError):
            reduce_recording(self.p)
