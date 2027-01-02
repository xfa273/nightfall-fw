import tempfile
import unittest
from pathlib import Path

import numpy as np

from analyze_yaw_test import clock_measurements, compare, latest, strobe_tick_us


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

    def test_clock_measurements(self):
        a = self.a
        self.assertIsNone(clock_measurements(a))
        # Signed v6 fields, wrap both clocks, and repeat each slow sample.
        k = (np.arange(len(a))//20).astype(np.int64)
        a[:, 31] = (0xffffc000 + np.rint(994*100*k*(1-.0015*2)/25)).astype(np.int64).astype(np.int32)
        a[:, 32] = (0xf0000000 + 100100*100*k).astype(np.int32)
        a[:, 33:35] = [-384, 3300]
        a[:, 35] = np.where(k < 11, 0xc701, 0xc702)
        a[:, 36] = 254
        a[:, 25] = 1500
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'clock.csv'
            info = clock_measurements(a, 994.02, output)
            self.assertEqual(len(output.read_text().splitlines()), k[-1]+2)
        self.assertEqual(info['status'], 'ok')
        self.assertEqual(info['cal_samples'], 11)
        self.assertEqual(info['freq_fine'], -2)
        self.assertAlmostEqual(info['cal']['temp_c'], 23.5)
        self.assertAlmostEqual(info['run']['vbat_est_v'], 3.868, delta=.001)
        self.assertAlmostEqual(info['cal_minus_strobe_us'], -.02, delta=.03)
        self.assertAlmostEqual(info['run']['tim5_us'], 994, delta=.001)
        self.assertEqual(info['integrator'], 'fixed_1ms')
        b = a.copy()
        b[:, 35] += 0x100
        b[:, 34] = np.where(k < 12, 3300, (33000 << 16) + 3300).astype(np.int32)
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)/'adaptive.csv'
            info = clock_measurements(b, 994.02, output)
            self.assertTrue(output.read_text().splitlines()[-1].endswith(',1003.0'))
        self.assertEqual(info['status'], 'ok')
        self.assertEqual(info['integrator'], 'imu_clock')
        self.assertEqual(info['max_spi_cycles'], 3300)
        self.assertEqual(info['run_period_min_us'], 1003)
        self.assertEqual(info['run_fixed_samples'], 1)
        b[100:120, 35] = 0xc8ff
        self.assertEqual(clock_measurements(b)['status'], 'partial')
        b[-20:, 34] = 1 << 16
        self.assertEqual(clock_measurements(b)['status'], 'invalid period code')
        b[-1, 35] = 0xc702
        with self.assertRaises(ValueError):
            clock_measurements(b)
        a[100:120, 35] = 0xc7ff
        self.assertEqual(clock_measurements(a)['status'], 'partial')
        a[180:200, 31] += 256
        self.assertEqual(clock_measurements(a)['status'], 'discontinuous clocks')
        a[:, 35] = 0xc7ff
        self.assertEqual(clock_measurements(a)['status'], 'no valid clock data')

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
