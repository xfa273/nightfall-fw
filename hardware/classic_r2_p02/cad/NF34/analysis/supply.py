"""Vary loaded supply voltage and winding inductance, holding Kt, R and leakage fixed.

Each comparison is for one geometry, its own monotone load curve and both
structural meshes. The maximum assumes ideal continuous duty adjustment.
Also evaluate holding the nominal W011 pressure when the electrical model
changes, even if it would exceed the target current.
"""

import argparse
from dataclasses import replace
from itertools import product
from math import isclose
from pathlib import Path

from axial_drag import FREQ
from contact_gap import data
from electrical import AREA, LIMIT, REFERENCE_PA, save
from headroom import envelope, ranking
from loaded_drive import caps, conditions
from operating import steady
from ranking import make_curve, moving_table, samples
from ripple import boundary_row, trace_bound
from tolerance import INDUCTANCE
from winding import Motor

BATT = (10.5, 11.1, 12.6)
SCREENS = (LIMIT, 0.99)


def limits(curves, bounds, motor, hz, limit):
    if not curves or set(curves) != set(bounds):
        raise ValueError("Match each curve to both grid screens")
    solve = envelope(motor, hz, limit)
    rows = []
    for k, curve in curves.items():
        _, both = conditions(curve, bounds[k], motor, hz, 0, solve, limit)
        if both["screen"] != "br07_10_both" or both["extra_mm"] != 0:
            raise ValueError("Unexpected support or bearing model")
        if both["pa"] is not None and not (
            32000 <= both["rpm"] <= min(v[0] for v in bounds[k].values())
            and both["rms_A"] <= limit + 1e-7
            and both["rpm"] <= both["upper_rpm"] <= both["rpm"] + 0.100001
        ):
            raise ArithmeticError("Inconsistent mounting or current screen")
        rows.append(
            {"geometry": k, "V": motor.bus_V, "L_uH": motor.inductance_uH, **both}
        )
    return ranking(rows)


def holding(curve, motor, hz, rpm):
    target = steady(curve, motor, hz, rpm)
    if target is None:
        raise ValueError("Insufficient DC voltage for this reference case")
    path = trace_bound(curve, motor, hz, rpm, tol_A=2e-5)
    if target["rms_A"] > path.rms_A + 1e-8:
        raise ArithmeticError("Missing path endpoint")
    return {
        "V": motor.bus_V,
        "L_uH": motor.inductance_uH,
        "hz": hz,
        "rpm": rpm,
        "pa": target["pa"],
        "duty": target["duty"],
        "mean_A": target["mean_A"],
        "rms_A": target["rms_A"],
        "peak_A": target["peak_A"],
        "copper_W": target["copper_W"],
        "bus_W": target["bus_W"],
        "path_low_A": path.rms_A,
        "path_high_A": path.upper_A,
        "path_witness_rpm": path.witness_rpm,
        "path_095": "over"
        if path.rms_A > LIMIT
        else "under"
        if path.upper_A <= LIMIT
        else "near",
    }


def study(root, codes):
    folder = root / "Moving/Families"
    table = moving_table(root)
    if len(set(codes)) != len(codes) or "W011" not in codes:
        raise ValueError("Expected W011 and distinct geometry names")
    curves = {k: make_curve(samples(table, k), AREA) for k in codes}
    mounts = {
        102: data(folder / "mounted_nodes.csv"),
        75: data(folder / "mounted_fine_nodes.csv"),
    }
    bounds = {k: caps(mounts, k) for k in codes}
    ref = {
        (r["geometry"], float(r["hz"])): r
        for r in data(folder / "loaded_drive.csv")
        if r["screen"] == "br07_10_both" and float(r["extra_mm"]) == 0
    }
    curve = curves["W011"]
    targets = {
        "Lift": curve.speed_at(REFERENCE_PA),
        "Heat": curve.speed_at(3000),
        "Bound": float(ref["W011", 100000]["rpm"]),
    }
    cap = min(v[0] for v in bounds["W011"].values())
    if not isclose(cap, targets["Bound"], abs_tol=1e-6):
        raise ValueError("The W011 operating reference has changed")
    total = []
    best = []
    points = []
    cross = []
    for v in BATT:
        m = replace(Motor(), bus_V=v)
        for label, n in targets.items():
            for cap_A in SCREENS:
                cross.append(
                    {"point": label, **boundary_row(curve, m, curve(n).pa, cap_A)}
                )
        for L, hz in product(INDUCTANCE, FREQ):
            motor = replace(m, inductance_uH=L)
            for label, n in targets.items():
                points.append({"point": label, **holding(curve, motor, hz, n)})
            previous = {}
            for limit in SCREENS:
                rows = limits(curves, bounds, motor, hz, limit)
                total.extend(rows)
                for r in rows:
                    k = r["geometry"]
                    if r["rpm"] < previous.get(k, 0) - 0.11:
                        raise ArithmeticError("Increasing current reduced the speed")
                    previous[k] = r["rpm"]
                    if motor == Motor() and limit == LIMIT:
                        rated = ref[k, hz]
                        if not isclose(float(rated["rpm"]), r["rpm"], abs_tol=0.11):
                            raise ValueError("Baseline differs from loaded drive: " + k)
                order = sorted(
                    (r for r in rows if r["pa"] is not None), key=lambda x: -x["pa"]
                )
                lead = order[0] if order else {}
                w = next(r for r in rows if r["geometry"] == "W011")
                best.append(
                    {
                        "V": v,
                        "L_uH": L,
                        "hz": hz,
                        "ceiling_A": limit,
                        "eligible": len(order),
                        "leading_geometry": lead.get("geometry"),
                        "leading_pa": lead.get("pa"),
                        "next_geometry": order[1]["geometry"]
                        if len(order) > 1
                        else None,
                        "next_pa": order[1]["pa"] if len(order) > 1 else None,
                        **{
                            "W011_" + k: w[k]
                            for k in (
                                "pa",
                                "rpm",
                                "duty",
                                "rms_A",
                                "copper_W",
                                "reason",
                                "shortfall_pct",
                            )
                        },
                    }
                )
    save(folder / "supply_limits.csv", total)
    save(folder / "supply_leaders.csv", best)
    save(folder / "supply_W011.csv", points)
    save(folder / "supply_W011_thresholds.csv", cross)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    study(**vars(p.parse_args()))
