"""Compare a mode 8 yaw test in a full UART V dump with Pixel USB60 captures."""
import argparse
import csv
import json
from itertools import zip_longest
from pathlib import Path

import numpy as np


def latest(path, case):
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


def compare(a, case, t, angle):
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
        lo, hi = j-50, j-10
        mask = (t > lo*stride*ratio) & (t < hi*stride*ratio)
        if mask.sum() < 6 or np.ptp(angle[mask]) > .35 or np.ptp(yaw[lo:hi]) > .25:
            raise ValueError('Insufficient stationary data')
        video.append(float(np.median(angle[mask])))
        gyro.append(float(np.median(yaw[lo:hi])))
        hold_changes.append(gyro[-1] - float(np.median(yaw[i+20:i+68])))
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
    p.add_argument('clip', type=Path)
    args = p.parse_args()
    print(json.dumps(compare(latest(args.dump, args.case), args.case,
                             *observations(args.clip)), indent=2))
