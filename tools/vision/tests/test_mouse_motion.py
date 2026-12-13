import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import mouse_motion


class TestMotion(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(720) / 240
        self.xy = np.zeros((len(self.t), 2, 2))
        self.xy[:, 1, 0] = 24
        self.scores = np.ones((len(self.t), 2))

    def detect(self):
        return mouse_motion.track(self.t, self.xy, self.scores)

    def drive(self, start=0.5, end=1.3, speed=500):
        self.xy[:, :, 0] += np.clip(self.t - start, 0, end - start)[:, None] * speed

    def test_two_runs_without_signals(self):
        self.drive()
        self.drive(2, 2.6)
        first, second = self.detect().runs
        for m, start, end in ((first, 0.5, 1.3), (second, 2, 2.6)):
            self.assertFalse(m.review)
            self.assertAlmostEqual(self.t[m.start], start, delta=0.025)
            self.assertAlmostEqual(self.t[m.end], end, delta=0.025)
            self.assertGreater(self.t[m.start] - self.t[m.first], 0.2)
            self.assertGreater(self.t[m.last] - self.t[m.end], 0.2)
        self.assertLess(first.last, second.first)

    def test_rest_and_lift(self):
        self.xy[::2, :, 0] += 0.3
        self.xy[370:, :, 0] += 480
        r = self.detect()
        self.assertFalse(r.runs)
        self.assertNotEqual(r.segment[369], r.segment[370])
        self.assertLess(np.max(np.abs(r.pose[:, 0] - self.xy[:, 0, 0])), 0.3)
        self.assertLess(np.median(r.speed), 1)

    def test_spike_and_bounded_gap(self):
        self.drive()
        self.xy[150, :, 0] += 125
        self.scores[170:172] = 0
        self.scores[200:208] = 0
        r = self.detect()
        for i in [150, 170, 171]:
            self.assertFalse(r.measured[i])
            self.assertAlmostEqual(r.pose[i, 0], (self.t[i] - 0.5) * 500)
        self.assertTrue(np.isnan(r.pose[200:208]).all())
        self.assertNotEqual(r.segment[199], r.segment[208])
        self.assertTrue(all("incomplete_rest" in m.review for m in r.runs))

    def test_spin_and_angle_wrap(self):
        angle = np.radians(160 + np.clip(self.t - 0.5, 0, 0.5) * 360)
        self.xy[:, 1] = 24 * np.column_stack([np.cos(angle), np.sin(angle)])
        r = self.detect()
        self.assertEqual(len(r.runs), 1)
        self.assertFalse(r.runs[0].review)
        self.assertAlmostEqual(r.pose[-1, 2] - r.pose[0, 2], 180.0)

    def test_slow_rollback_after_short_pause(self):
        self.drive()
        self.drive(1.33, 1.55, -36)
        (m,) = self.detect().runs
        self.assertIn("rollback", m.review)
        self.assertGreater(self.t[m.end], 1.51)
        self.assertAlmostEqual(self.t[m.start + m.rollback_offset], 1.3, delta=0.035)
        self.assertAlmostEqual(m.rollback_mm, 36 * 0.22, delta=0.5)

    def test_hand_return_and_clipped_start(self):
        self.drive(0, 0.45, -400)
        (m,) = self.detect().runs
        self.assertIn("incomplete_rest", m.review)
        self.assertIn("non_forward_motion", m.review)

    def test_bad_geometry_and_timestamps(self):
        self.xy[:, 1, 0] = 49
        r = self.detect()
        self.assertFalse(r.measured.any())
        self.assertFalse(r.runs)
        self.t[400] = self.t[399]
        with self.assertRaises(ValueError):
            self.detect()

    def test_retimed_slow_motion_is_not_silent_rest(self):
        self.t *= 8
        with self.assertRaisesRegex(ValueError, "HFR"):
            self.detect()

    def test_large_time_gap_is_a_boundary(self):
        self.drive()
        self.t[200:] += 0.25
        result = self.detect()
        self.assertNotEqual(result.segment[199], result.segment[200])
        self.assertTrue(all(m.review for m in result.runs))
