"""Compare a mode 8 yaw test in a full UART V dump with Pixel USB60 captures."""
import argparse
import csv
import json
from itertools import zip_longest
from pathlib import Path

import numpy as np


def latest(path, case, from_end=1):
    """Keep sequence-zero boundaries, including if a newer run was aborted."""
    groups = []
    for line in path.read_text().splitlines():
        if not line or not line[0].isdigit():
            continue
        fields = line.split(',')
        if len(fields) != 37:
            raise ValueError("Expected v6 CSV records")
        if not groups or fields[1] == '0':
            groups.append([])
        groups[-1].append(fields)
    identity = ['8', str(case), '255', str(ord('D' if case == 5 else 'Y'))]
    for group in reversed(groups):
        if group[0][2:6] != identity:
            continue
        from_end -= 1
        if from_end != 0:
            continue
        if any(r[2:6] != identity for r in group):
            raise ValueError("Mixed trace contexts")
        a = np.asarray(group, float)
        if not np.array_equal(a[:, 1], np.arange(len(a))) or not np.isfinite(a).all():
            raise ValueError("Incomplete trace, use the full V dump")
        if np.any(a[:, 30].astype(int) & 0x0f00):
            raise ValueError("Aborted yaw test")
        return a
    raise ValueError("No matching yaw test")


def centre(image, x, y):
    """Refine the half-resolution detector's LED peak with the red spot centroid."""
    x, y = round(x), round(y)
    patch = image[y-5:y+6, x-5:x+6]
    if patch.shape != (11, 11, 3):
        return None
    blue, green, red = patch.astype(float).transpose(2, 0, 1)
    weights = (red-115).clip(0) * (red-.5*(blue+green)).clip(0, 70)
    if weights.sum() < 500:
        return None
    dy, dx = np.indices(red.shape) - 5
    return (np.array([x, y]) +
            np.sum(np.array([dx, dy])*weights, axis=(1, 2))/weights.sum())


def observations(folder):
    import av
    meta = json.loads((folder/'stream.json').read_text())
    if not meta['complete'] or meta['machine'] != 'mini_r2_1':
        raise ValueError('Expected a complete mini_r2_1 clip')
    with (folder/'frames.csv').open() as file:
        rows = list(csv.DictReader(file))
    data = []
    with av.open(str(folder/'hfr_capture.mp4')) as video:
        video.streams.video[0].thread_type = 'AUTO'
        for frame, row in zip_longest(video.decode(video=0), rows):
            if frame is None or row is None:
                raise ValueError("Video and sensor frame counts differ")
            if abs(frame.time - float(row['video_pts_s'])) > .00001:
                raise ValueError('Frame timestamp mismatch')
            t = (int(row['sensor_ns']) - meta['first_sensor_ns'])*1e-9
            if not meta['strobe_start_s'] <= t <= meta['strobe_end_s'] or not row['front_x']:
                continue
            image = frame.to_ndarray(format='bgr24')
            pts = [centre(image, float(row[k+'_x']), float(row[k+'_y']))
                   for k in ('front', 'rear_a', 'rear_b')]
            if any(pt is None for pt in pts):
                continue
            front, left, right = pts
            dx, dy = front - (left + right)/2
            if abs(np.hypot(dx, dy)/meta['px_mm']-65.2) > 4:
                continue
            if abs(np.linalg.norm(left-right)/meta['px_mm']-28.45) > 4:
                continue
            data.append([t, np.arctan2(-dy, dx)])
    if len(data) < 100:
        raise ValueError("Insufficient three-LED observations")
    t, angle = np.asarray(data).T
    return t-t[0], np.rad2deg(np.unwrap(angle))


def spans(mask):
    return np.flatnonzero(np.diff(np.r_[0, mask, 0])).reshape(-1, 2)


def strobe_tick_us(t, scores):
    """Estimate TIM5 period from phase drift near 201 Hz on fixed USB60 clips."""
    if len(t) < 300 or not .016 < np.median(np.diff(t)) < .017 or np.any(np.diff(t) <= 0):
        return None
    s = np.clip(scores, 220, 310)
    times, phases = [], []
    for centre_s in np.arange(t[0]+.2, t[-1]-.2, .1):
        mask = np.abs(t-centre_s) < .2
        if mask.sum() < 16:
            continue
        phasor = np.mean((s[mask]-s[mask].mean()) * np.exp(-2j*np.pi*201*t[mask]))
        if abs(phasor) > 2:
            times.append(centre_s)
            phases.append(np.angle(phasor))
    if len(times) < 30 or times[-1]-times[0] < .9*np.ptp(t) or max(np.diff(times)) > .31:
        return None
    cycles = np.unwrap(phases)/(2*np.pi)
    slope, intercept = np.polyfit(times, cycles, 1)
    residual = cycles - (slope*np.asarray(times) + intercept)
    if max(abs(np.diff(cycles))) > .35 or np.std(residual) > .15:
        return None
    # A flash is triggered every five TIM5 interrupts.
    return float(1e6/(5*(201+slope)))


def clip_tick_us(folder):
    meta = json.loads((folder/'stream.json').read_text())
    with (folder/'frames.csv').open() as file:
        rows = list(csv.DictReader(file))
    if not rows or not all(row.get('score') for row in rows):
        return None
    t = np.array([int(row['sensor_ns'])-meta['first_sensor_ns'] for row in rows])*1e-9
    valid = (t > meta['strobe_start_s']+.1) & (t < meta['strobe_end_s']-.1)
    return strobe_tick_us(t[valid], np.array([float(row['score']) for row in rows])[valid])


def clock_measurements(a, strobe_us=None, csv_path=None):
    """Read the mode 8 clock extension. Ignore legacy wall-observation fields."""
    tag = a[:, 35].astype(int)
    adaptive = bool(np.isin(tag, [0xc800, 0xc801, 0xc802, 0xc8ff]).any())
    if adaptive and np.isin(tag, [0xc701, 0xc702, 0xc7ff]).any():
        raise ValueError('Mixed fixed and adaptive yaw clock records')
    base = 0xc800 if adaptive else 0xc700
    marked = np.isin(tag, [base + 1, base + 2, base + 255])
    if not marked.any():
        return None
    # Each compact slow record holds the most recent sample, often repeated
    # across many rows. DWT and timestamp can each wrap once per test.
    valid = np.flatnonzero(marked & (tag != base + 255))
    if len(valid):
        valid = valid[np.r_[True, np.diff(a[valid, 32]) != 0]]
    data = a[valid].astype(np.int64)
    cal = tag[valid] == base + 1
    result = dict(cal_samples=int(cal.sum()), run_samples=int((~cal).sum()),
                  error_spans=len(spans(tag == base + 255)),
                  integrator='imu_clock' if adaptive else 'fixed_1ms')
    if len(data) == 0:
        return dict(result, status='no valid clock data')
    if adaptive:
        # C8 high word is unsigned even when the packed v6 field is negative.
        code = (data[:, 34] >> 16) & 0xffff
        data[:, 34] &= 0xffff
        if np.any((code != 0) & ((code < 15000) | (code > 45000))):
            return dict(result, status='invalid period code')
        periods = np.where(code, 970 + code/1000, np.nan)
        used = periods[(~cal) & (code > 0)]
        result.update(yaw_scale=1.00453, run_fixed_samples=int(((~cal) & (code == 0)).sum()))
        if len(used):
            result.update(run_period_min_us=float(used.min()), run_period_max_us=float(used.max()))
    f = int(data[0, 36])
    if not 0 <= f <= 255 or np.any(data[:, 36] != f):
        return dict(result, status='invalid FREQ_FINE')
    fine = f if f < 128 else f-256
    imu_us = 25/(1+.0015*fine)
    dwt = np.r_[0, np.cumsum(np.diff(data[:, 32]) & 0xffffffff)]
    imu = np.r_[0, np.cumsum(np.diff(data[:, 31]) & 0xffffffff)]
    temp = 25+data[:, 33]/256
    # mini r2.1 battery-divider ratio and nominal VDDA, as in f413_hw_diag.
    volts = data[:, 25]*3.3*3.2/4095
    result.update(freq_fine=fine, imu_tick_us=imu_us, max_spi_cycles=int(max(data[:, 34])))
    if csv_path is not None:
        with csv_path.open('w', newline='') as file:
            out = csv.writer(file)
            out.writerow(['seq', 'phase', 'dwt_cycles', 'imu_ticks', 'spi_cycles',
                          'temp_c', 'adc_vbat', 'vbat_est_v'] + (['period_us'] if adaptive else []))
            for i, (row, is_cal, c, v) in enumerate(zip(data, cal, temp, volts)):
                out.writerow([row[1], 'cal' if is_cal else 'run', row[32] & 0xffffffff,
                              row[31] & 0xffffffff, row[34], c, row[25], v] +
                             ([periods[i] if code[i] else ''] if adaptive else []))
    if (cal.sum() < 8 or (~cal).sum() < 20 or np.any(np.diff(cal.astype(int)) > 0)
            or np.any((data[:, 34] <= 0) | (data[:, 34] > 10000))):
        return dict(result, status='insufficient or invalid samples')
    # Reject counter resets, torn reads, stalled timestamps and long gaps.
    dc = np.diff(dwt)
    if (np.any(dc < 4000000) or np.any(dc > 35000000)
            or np.any(abs(np.diff(imu)*imu_us*100 - dc) > .05*dc)):
        return dict(result, status='discontinuous clocks')

    def fit(mask):
        x = dwt[mask]/100100.0
        y = imu[mask]*imu_us
        slope, intercept = np.polyfit(x, y, 1)
        residual = float(np.max(abs(y-(slope*x+intercept))))
        return dict(tim5_us=float(slope), max_residual_us=residual,
                    temp_c=float(np.median(temp[mask])),
                    vbat_est_v=float(np.median(volts[mask])))

    result['cal'] = fit(cal)
    result['run'] = fit(~cal)
    if strobe_us is not None:
        result['cal_minus_strobe_us'] = result['cal']['tim5_us']-strobe_us
        result['run_minus_strobe_us'] = result['run']['tim5_us']-strobe_us
    result['status'] = 'ok' if not result['error_spans'] else 'partial'
    return result


def compare(a, case, t, angle, early=False):
    flags = a[:, 30].astype(int)
    yaw = a[:, 8]*.001
    stride = 10 if case == 5 else 5
    ratio = t[-1]/(len(yaw)*stride)
    if not .00098 < ratio < .00102 or np.any(np.diff(t) <= 0):
        raise ValueError("Check clip duration and log pairing")
    if np.max(np.diff(t)) > .18 or np.any(abs(np.diff(angle)) > 750*np.diff(t)+4):
        raise ValueError("Ambiguous turn count or discontinuous LED observations")
    result = {'test': case, 'observations': len(t), 'apparent_tick_us': ratio*1e6}
    if case == 5:
        active = np.flatnonzero(flags & 2)
        if not 2950 <= len(active) <= 3050 or np.any(a[:, 19:21]):
            raise ValueError('Missing passive interval or nonzero drive')
        x = active*stride*ratio
        match = (t > x[0]+.2) & (t < x[-1]-.2)
        result.update(gyro_dps=float(np.polyfit(x, yaw[active], 1)[0]),
                      video_dps=float(np.polyfit(t[match], angle[match], 1)[0]),
                      video_range_deg=float(np.ptp(angle[match])))
        return result

    # Compare settled headings. Never force the video to the commanded turn count.
    stops = spans((flags & 8) != 0)
    if len(stops) != 3 or np.any(abs(np.diff(stops, axis=1)-200) > 15):
        raise ValueError('Expected three full stationary intervals')
    for (i, j), bit in zip(zip(stops[:-1, 1], stops[1:, 0]), (16, 4)):
        if not 840 < j-i < 890 or not np.all(flags[i:j] & bit):
            raise ValueError('Unexpected spin profile')
    video, gyro, hold_changes = [], [], []
    for i, j in stops:
        # The active hold can move again after several hundred ms. Compare the
        # last settled 200 ms, leaving 50 ms for flash boundary uncertainty.
        lo, hi = (i+20, i+68) if early else (j-50, j-10)
        mask = (t > lo*stride*ratio) & (t < hi*stride*ratio)
        if mask.sum() < 6 or np.ptp(angle[mask]) > .35 or np.ptp(yaw[lo:hi]) > .25:
            raise ValueError('Insufficient stationary data')
        video.append(float(np.median(angle[mask])))
        gyro.append(float(np.median(yaw[lo:hi])))
        hold_changes.append(float(np.median(yaw[j-50:j-10]) - np.median(yaw[i+20:i+68])))
    result['hold_window'] = 'early' if early else 'late'
    result['final_hold_to_end_deg'] = float(yaw[stops[-1, 1]-1] -
                                             np.median(yaw[stops[-1, 0]+20:stops[-1, 0]+68]))
    for name, v, g, sign in zip(('right', 'left'), np.diff(video), np.diff(gyro), (-1, 1)):
        if abs(v - sign*1800) > 90 or abs(g - sign*1800) > 10:
            raise ValueError('Unexpected direction or revolution count')
        result[name] = dict(video_deg=float(v), gyro_deg=float(g),
                            video_minus_gyro_per_turn_deg=float((v-g)/5),
                            video_over_gyro=float(v/g))
    result['net_video_deg'] = video[-1]-video[0]
    result['net_gyro_deg'] = gyro[-1]-gyro[0]
    result['gyro_hold_changes_deg'] = hold_changes
    result['combined_video_over_gyro'] = float(np.sum(np.abs(np.diff(video))) /
                                                np.sum(np.abs(np.diff(gyro))))
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dump', type=Path)
    p.add_argument('case', type=int, choices=(5, 6))
    p.add_argument('clip', type=Path, nargs='?', help='optional for clock-only diagnostics')
    p.add_argument('--clock-only', action='store_true', help='skip pose fitting, keep flash timing')
    p.add_argument('--clock-csv', type=Path, help='save distinct MCU/IMU observations')
    p.add_argument('--from-end', type=int, default=1, help='1 = newest matching test, 2 = previous')
    p.add_argument('--early', action='store_true', help='compare 100–340 ms into each active hold')
    args = p.parse_args()
    if args.from_end < 1 or (args.early and args.case != 6):
        p.error('Use positive --from-end and only specify --early for case 6')
    a = latest(args.dump, args.case, args.from_end)
    clock_only = args.clock_only or not args.clip
    result = ({'test': args.case} if clock_only else
              compare(a, args.case, *observations(args.clip), early=args.early))
    tick = clip_tick_us(args.clip) if args.clip else None
    if args.clock_csv and args.clock_csv.exists():
        p.error('Choose a new --clock-csv path')
    result['clock'] = clock_measurements(a, tick, args.clock_csv)
    if not result['clock'] and (args.clock_csv or clock_only):
        p.error('Selected trace has no clock samples')
    result['strobe_tick_us'] = tick
    if (not clock_only and args.case == 6 and tick is not None
            and (result['clock'] or {}).get('integrator') != 'imu_clock'):
        result['ratio_with_measured_dt'] = result['combined_video_over_gyro']*1000/tick
    print(json.dumps(result, indent=2))
