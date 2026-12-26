"""Reachable equilibrium in each independent motor and skirt scenario.

Compare the same set of discrete uncertainties at each frequency. Controller
and load are assumed known in each individual calculation. These counts have
no probability interpretation. Never infer a duty schedule from this table.
"""

import argparse
from dataclasses import replace
from itertools import product
from pathlib import Path

from electrical import HZ, LIMIT, REFERENCE_PA, save, scenario
from operating import Curve, steady
from tolerance import INDUCTANCE, combinations
from winding import reachable


def analyze(curve, motor, hz, ceiling, bins):
    n, p = reachable(motor, hz, curve.torque, ceiling, curve.speeds[-1], bins)
    resolved = n >= curve.speeds[0]
    air = curve(n) if resolved else None
    if not resolved:
        reason = "below_map"
    elif n >= curve.speeds[-1] - 1e-5:
        reason = "map"
    elif p.duty > 1 - 1e-6:
        reason = "voltage"
    else:
        reason = "rms"
    if p is not None:
        assert p.rms_A <= ceiling + 1e-7
        assert abs(p.power_balance(motor, n)) < 1e-8
    row = {
        **scenario(motor),
        "effective_mm2": curve.area,
        "hz": hz,
        "limit_A": ceiling,
        "reason": reason,
        "max_rpm": n if resolved else None,
        "max_Pa": air.pa if resolved else None,
        "rms_A_at_max": p.rms_A if resolved else None,
        "mean_A_at_max": p.mean_A if resolved else None,
        "peak_A_at_max": p.peak_A if resolved else None,
    }
    for label, target in [
        ("400gf", curve.speed_at(REFERENCE_PA)),
        ("2kPa", curve.speed_at(2000.0)),
        ("3kPa", curve.speed_at(3000.0)),
        ("50krpm", 50000.0),
    ]:
        st = steady(curve, motor, hz, target)
        if target < n - 1e-5:
            assert st and st["rms_A"] < ceiling + 1e-7
        row["reaches_" + label] = int(target <= n)
        row["rms_A_" + label] = st["rms_A"] if st else None
        row["copper_W_" + label] = st["copper_W"] if st else None
    return row


def summarize(records, hz, inductance=None):
    sub = [
        r
        for r in records
        if r["hz"] == hz and (inductance is None or r["L_uH"] == inductance)
    ]
    valid = [r for r in sub if r["max_rpm"] is not None]
    line = {
        "hz": hz,
        "L_uH": inductance or "all",
        "tested": len(sub),
        **{
            s: sum(r["reason"] == s for r in sub)
            for s in ("below_map", "map", "voltage", "rms")
        },
        "min_resolved_Pa": min((r["max_Pa"] for r in valid), default=None),
        "max_resolved_Pa": max((r["max_Pa"] for r in valid), default=None),
    }
    for label in ("400gf", "2kPa", "3kPa", "50krpm"):
        line["reaches_" + label] = sum(r["reaches_" + label] for r in sub)
        values = [r["rms_A_" + label] for r in sub if r["rms_A_" + label] is not None]
        line["voltage_ok_" + label] = len(values)
        line["min_rms_A_" + label] = min(values, default=None)
        line["max_rms_A_" + label] = max(values, default=None)
    return line


def study(folder, bins=220):
    curves = {a: Curve.read(folder / "fan_map.csv", a) for a in (0.2, 0.9, 1.5)}
    raw, stats = [], []
    for hz in HZ:
        points = [
            analyze(curves[area], replace(m, inductance_uH=L), hz, LIMIT, bins)
            for (m, area), L in product(combinations(), INDUCTANCE)
        ]
        raw.extend(points)
        stats.extend(summarize(points, hz, L) for L in (None, *INDUCTANCE))
        print(f"{hz:.1f} Hz, {len(points)} cases", flush=True)
    save(folder / "Electrical/reachable_corners.csv", raw)
    save(folder / "Electrical/reachable_stats.csv", stats)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--bins", type=int, default=220)
    args = ap.parse_args()
    study(args.folder, args.bins)
