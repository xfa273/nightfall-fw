"""Estimate R, L and Ke offline from synchronized motor terminal recordings.

Each CSV is a continuous window. Use several speeds and both current slopes.
Torque constant in mNm/A is inferred from Ke by SI reciprocity. This does
not measure brush drag, permissible current, motor temperature or speed.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HEADER = ("time_s", "terminal_V", "motor_A", "rpm")


def read(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        r = csv.reader(f)
        if tuple(next(r)) != HEADER:
            raise ValueError(f"Use {HEADER} in {path}")
        a = np.asarray(list(r), dtype=float)
    if a.ndim != 2 or a.shape[0] < 16 or a.shape[1] != 4 or not np.isfinite(a).all():
        raise ValueError(f"Invalid shape or non-finite trace in {path}")
    t, V, I, n = a.T
    if np.min(np.diff(t)) <= 0 or np.min(n) < 0:
        raise ValueError(f"Time must increase and rpm must be nonnegative in {path}")
    return t, V, I, n


def intervals(trace, span=8, cutoff=0.04, jump=1.0):
    """Integrate V = R I + L dI/dt + Ke omega + Vbrush over edge-free intervals."""
    t, V, I, n = trace
    if span < 2 or cutoff < 0 or jump <= 0:
        raise ValueError("Check window parameters")
    good = (np.minimum(I[:-1], I[1:]) >= cutoff) & (abs(np.diff(V)) < jump)
    a, b = np.flatnonzero(np.diff(np.r_[False, good, False])).reshape(-1, 2).T
    starts = [
        np.arange(lo, hi - span + 1, span)
        for lo, hi in zip(a, b, strict=True)
        if hi - lo >= span
    ]
    if not starts:
        raise ValueError("No positive-current intervals; check time resolution")
    start = np.concatenate(starts)
    end = start + span
    dt = t[end] - t[start]

    def avg(y):
        c = np.r_[0, np.cumsum(0.5 * (y[1:] + y[:-1]) * np.diff(t))]
        return (c[end] - c[start]) / dt

    x = np.column_stack(
        (
            avg(I),
            1.0e-6 * (I[end] - I[start]) / dt,
            avg(n) * np.pi / 30000,
            np.ones(len(start)),
        )
    )
    return x, avg(V)


def identify(traces, span=8, cutoff=0.04, jump=1.0, brush=False):
    blocks = [intervals(t, span, cutoff, jump) for t in traces]
    A = np.vstack([x for x, y in blocks])
    y = np.concatenate([y for x, y in blocks])
    if not brush:
        A = A[:, :3]
    scales = np.sqrt(np.mean(A * A, axis=0))
    if len(y) < 12 or np.any(scales < 1e-8):
        raise ValueError("Need more informative speed and current samples")
    cond = np.linalg.cond(A / scales)
    if cond > 150:
        raise ValueError(
            "Poorly independent observations. Include several loads and speeds."
        )
    coefs = (
        least_squares(
            lambda v: (A / scales) @ v - y,
            np.ones(len(scales)),
            bounds=(0, np.inf),
            loss="soft_l1",
            f_scale=0.05,
            gtol=1e-12,
            ftol=1e-12,
            xtol=1e-12,
        ).x
        / scales
    )
    if min(coefs[:3]) < 1.0e-5:
        raise ValueError(
            "Fit reached a physical bound. Check voltage/current sign and timing."
        )
    diff = A @ coefs - y
    return {
        "resistance": coefs[0],
        "inductance_uH": coefs[1],
        "k": coefs[2],
        "brush_V": coefs[3] if brush else 0.0,
        "windows": len(y),
        "scaled_condition": cond,
        "residual_rms_V": np.sqrt(np.mean(diff**2)),
        "residual_p95_V": np.percentile(abs(diff), 95),
        "trace_count": len(blocks),
        "min_rpm": min(t[3].min() for t in traces),
        "max_rpm": max(t[3].max() for t in traces),
        "max_interval_s": max(np.max(np.diff(t[0])) for t in traces),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("files", nargs="*", type=Path)
    ap.add_argument("--header", action="store_true")
    ap.add_argument("--span", type=int, default=8)
    ap.add_argument("--cutoff", type=float, default=0.04)
    ap.add_argument("--jump", type=float, default=1.0)
    ap.add_argument("--brush", action="store_true")
    args = ap.parse_args()
    if args.header:
        print(",".join(HEADER))
    elif args.files:
        data = [read(path) for path in args.files]
        print(
            json.dumps(
                identify(data, args.span, args.cutoff, args.jump, args.brush),
                indent=2,
                allow_nan=False,
            )
        )
    else:
        ap.error("Provide synchronized traces or request --header.")
