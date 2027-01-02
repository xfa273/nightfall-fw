import tempfile
import unittest
from pathlib import Path

import numpy as np

from analyze_yaw_test import compare, latest, strobe_tick_us


class YawTest(unittest.TestCase):
    def setUp(self):
        self.a = np.zeros((2574, 37))
        a = self.a
        a[:, 1] = np.arange(len(a))
        a[:, 2:6] = [8, 6, 255, ord('Y')]
        a[:, 30] = 0x8000 + np.repeat([0, 8, 16, 8, 4, 8, 0],
                                       [240, 200, 864, 200, 864, 200, 6])
        a[:, 8] = np.interp(a[:, 1], [440, 1304, 1504, 2368],
                            [0, -1800000, -1800000, 0])
        self.t = np.arange(0, len(a)*5*.000994, 1/60)
        self.angle = 78 + np.interp(self.t, a[:, 1]*5*.000994, a[:, 8])*.001002

    def test_signed_spins(self):
        obs = np.degrees(np.unwrap(np.radians(self.angle % 360)))
        result = compare(self.a, 6, self.t, obs)
        self.assertAlmostEqual(result['right']['video_minus_gyro_per_turn_deg'], -.72)
        self.assertAlmostEqual(result['left']['video_minus_gyro_per_turn_deg'], .72)
        self.assertAlmostEqual(result['net_video_deg'], 0.)
        self.assertAlmostEqual(result['combined_video_over_gyro'], 1.002)
        self.assertAlmostEqual(result['apparent_tick_us'], 994., delta=2)

    def test_late_hold_correction(self):
        change = np.interp(self.a[:, 1], [2450, 2510], [0, -1400])
        self.a[:, 8] += change
        self.angle += np.interp(self.t, self.a[:, 1]*5*.000994, change)*.001
        result = compare(self.a, 6, self.t, self.angle)
        self.assertAlmostEqual(result['net_video_deg'], -1.4)
        self.assertAlmostEqual(result['net_gyro_deg'], -1.4)
        self.assertAlmostEqual(result['gyro_hold_changes_deg'][-1], -1.4)
        self.a[2520:2568, 8] -= np.arange(48)*20
        with self.assertRaisesRegex(ValueError, 'stationary'):
            compare(self.a, 6, self.t, self.angle)
        result = compare(self.a, 6, self.t, self.angle, early=True)
        self.assertAlmostEqual(result['net_video_deg'], 0.)
        self.assertAlmostEqual(result['net_gyro_deg'], 0.)
        self.assertLess(result['final_hold_to_end_deg'], -2)
        self.a[2390:2430, 8] += np.arange(40)*20
        with self.assertRaisesRegex(ValueError, 'stationary'):
            compare(self.a, 6, self.t, self.angle, early=True)

    def test_phase_tick(self):
        t = self.t
        for tick in (993.95, 997.17):
            scores = 265 + 45*np.cos(2*np.pi*2e5/tick*t)
            self.assertAlmostEqual(strobe_tick_us(t, scores), tick, delta=.05)
        self.assertIsNone(strobe_tick_us(t, np.full_like(t, 280)))
        self.assertIsNone(strobe_tick_us(t[::2], scores[::2]))

    def test_bad_video(self):
        with self.assertRaises(ValueError):
            compare(self.a, 6, self.t, -self.angle)
        keep = (self.t < 3) | (self.t > 3.5)
        with self.assertRaises(ValueError):
            compare(self.a, 6, self.t[keep], self.angle[keep])

    def test_static(self):
        a = np.zeros((3123, 37))
        a[120:-3, 30] = 0x8002
        a[:, 8] = np.arange(len(a))*.5
        t = np.arange(0, len(a)*.01, 1/60)
        result = compare(a, 5, t, np.zeros_like(t))
        self.assertAlmostEqual(result['gyro_dps'], .05, delta=.0001)
        self.assertEqual(result['video_dps'], 0)
        a[234, 19] = 1
        with self.assertRaises(ValueError):
            compare(a, 5, t, np.zeros_like(t))

    def test_newer_abort_or_incomplete(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/'dump.log'
            for rows in (self.a[1:], self.a):
                rows[-1, 30] = 0x8100
                np.savetxt(p, rows, fmt='%d', delimiter=',')
                with self.assertRaises(ValueError):
                    latest(p, 6)
            self.a[-1, 30] = 0x8000
            np.savetxt(p, self.a, fmt='%d', delimiter=',')
            np.testing.assert_array_equal(latest(p, 6)[:, 1], self.a[:, 1])
            with p.open('a') as f:
                np.savetxt(f, rows[[0, -1]], fmt='%d', delimiter=',')
            with self.assertRaises(ValueError):
                latest(p, 6)
            np.testing.assert_array_equal(latest(p, 6, 2), self.a.astype(int))
            with self.assertRaises(ValueError):
                latest(p, 6, 3)
