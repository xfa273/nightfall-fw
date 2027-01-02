"""Offline RMS and I²R audit of an existing motor-lead current recording.

Both t and i must be synchronous raw samples, including freewheel current.
The first full bin starts at --start (align it to an observed PWM edge).
Linearly interpolate current, integrate its square exactly on each segment.
This cannot recover undersampled switching edges or calibrate a probe.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def integrals(t, i, at):
    dt = np.diff(t)
    start = i[:-1]
    slope = np.diff(i) / dt
    j = np.clip(np.searchsorted(t, at, side="right") - 1, 0, len(t) - 2)
    tau = at - t[j]

    def evaluate(h, c, g):
        return h * (c + 0.5 * g * h), h * (c * c + h * g * (c + h * g / 3))

    whole = evaluate(dt, start, slope)
    part = evaluate(tau, start[j], slope[j])
    return tuple(
        np.r_[0.0, np.cumsum(a)][j] + b for a, b in zip(whole, part, strict=True)
    )


def audit(times, current, hz, resistance=3.3, threshold=0.95, start=None, stop=None):
    t, i = np.asarray(times, dtype=float), np.asarray(current, dtype=float)
    if (
        t.ndim != 1
        or i.shape != t.shape
        or len(t) < 3
        or np.min(np.diff(t)) <= 0
        or not np.isfinite(t).all()
        or not np.isfinite(i).all()
    ):
        raise ValueError("Sample pairs must be finite with increasing time")
    a = t[0] if start is None else start
    b = t[-1] if stop is None else stop
    if (
        not np.isfinite([a, b, hz, resistance, threshold]).all()
        or min(hz, resistance, threshold) <= 0
        or not t[0] <= a < b <= t[-1]
    ):
        raise ValueError("Check time interval, hz, resistance and threshold")
    count = int(np.floor((b - a) * hz + 1.0e-8))
    if count < 1 or count * 2 > len(t) - 1:
        raise ValueError("Insufficient samples or no complete period")
    edges = a + np.arange(count + 1) / hz
    edges[-1] = min(b, edges[-1])
    first, second = integrals(t, i, edges)
    lengths = np.diff(edges)
    mu = np.diff(first) / lengths
    m2 = np.maximum(0.0, np.diff(second) / lengths)
    rms = np.sqrt(m2)
    left = np.searchsorted(t, edges, side="left")
    right = np.searchsorted(t, edges, side="right")
    x = np.interp(edges, t, i)
    step = np.diff(t)[max(0, right[0] - 1) : left[-1]]
    if np.max(step) * hz > 0.50 + 1e-7:
        raise ValueError("At least one gap exceeds half a PWM period")
    top = np.maximum(abs(x[1:]), abs(x[:-1]))
    for j, (lo, hi) in enumerate(zip(left[:-1], right[1:], strict=True)):
        top[j] = max(top[j], abs(i[lo:hi]).max(initial=0.0))
    over = np.r_[False, rms > threshold + 1e-10, False]
    spans = np.flatnonzero(np.diff(over)).reshape(-1, 2)
    elapsed = edges[-1] - edges[0]
    energy = resistance * (second[-1] - second[0])
    result = {
        "cycles": count,
        "pwm_Hz": float(hz),
        "resistance_ohm": float(resistance),
        "window_s": [float(edges[0]), float(edges[-1])],
        "unused_tail_s": float(b - edges[-1]),
        "max_sample_gap_fraction": float(step.max() * hz),
        "motor_mean_A": float((first[-1] - first[0]) / elapsed),
        "motor_rms_A": float(np.sqrt(energy / resistance / elapsed)),
        "peak_absolute_sample_A": float(top.max()),
        "max_period_rms_A": float(rms.max()),
        "max_period_start_s": float(edges[rms.argmax()]),
        "threshold_A": float(threshold),
        "cycles_over_threshold": int(over.sum()),
        "longest_over_threshold_s": float(
            max((edges[y] - edges[x] for x, y in spans), default=0.0)
        ),
        "copper_J": float(energy),
        "mean_copper_W": float(energy / elapsed),
    }
    return result, np.column_stack(
        [edges[:-1], edges[1:], mu, rms, top, resistance * m2]
    )


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as fp:
        fields = next(csv.reader(fp))
        if any(fields.count(k) != 1 for k in ("time_s", "motor_A")):
            raise ValueError("Provide time_s and motor_A columns")
        data = np.loadtxt(
            fp,
            delimiter=",",
            usecols=(fields.index("time_s"), fields.index("motor_A")),
            ndmin=2,
            comments=None,
        )
    return data.T


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("input", type=Path)
    ap.add_argument("--hz", type=float, required=True)
    ap.add_argument("--threshold", type=float, default=0.95)
    ap.add_argument("--resistance", type=float, default=3.3)
    ap.add_argument("--start", type=float)
    ap.add_argument("--stop", type=float)
    ap.add_argument("--periods", type=Path)
    q = ap.parse_args()
    summary, table = audit(
        *read(q.input), q.hz, q.resistance, q.threshold, q.start, q.stop
    )
    if q.periods:
        with q.periods.open("x") as fp:
            np.savetxt(
                fp,
                table,
                fmt="%.12g",
                delimiter=",",
                comments="",
                header="begin_s,end_s,mean_A,rms_A,absolute_max_A,copper_W",
            )
    print(json.dumps(summary, indent=2, allow_nan=False))
