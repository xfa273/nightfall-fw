"""Sensitivity of rotor selection to additional thrust-dependent friction.

No bearing dimensions or measured thrust capacity are inferred. Both mesh
screens are applied without mixing their nodal fields. The load of each
candidate comes from its own sliding-grid operating point at every speed.
These are comparison limits with ideal current regulation, not ratings.
"""

import argparse
from math import isclose, pi
from pathlib import Path

from axial_drag import EFFECTIVE_MM, FREQ, WithBearing
from contact_gap import data
from electrical import AREA, LIMIT, save
from headroom import envelope, ranking, screen
from mounted_sweep import select_mount
from operating import steady
from ranking import make_curve, moving_table, samples
from winding import Motor


def caps(groups, k):
    """Same support and stress screen, independently evaluated on both meshes."""
    out = {}
    for mesh, rows in groups.items():
        mount = select_mount(rows, k, "br07")
        n, reason = mount.first_boundary(0.10, 10)
        if n is None:
            raise ValueError(f"Missing mechanical screen for {k} at {mesh}")
        out[mesh] = n, reason
    if set(out) != {75, 102}:
        raise ValueError("Both structural grids are required")
    return out


def conditions(curve, screens, motor, hz, c, solve, limit=LIMIT):
    # The interval test for a traversable speed range assumes a monotone
    # load. Air torque is checked by Curve. Check thrust independently too:
    # the torque sum is evaluated after interpolation of the two quantities.
    if any(a.thrust > b.thrust for a, b in zip(curve.knots, curve.knots[1:])):
        raise ValueError("Nonmonotone load invalidates the interval bound")
    bearing = WithBearing(curve, c)
    bound = solve(bearing)
    for mode, cap in (
        ("electrical", None),
        ("br07_10_both", min(s[0] for s in screens.values())),
    ):
        n, top, pa, hi, reason = screen(curve, bound, cap, 32000 if cap else 0)
        row = {
            "screen": mode,
            "hz": hz,
            "ceiling_A": limit,
            "CdA_mm2": curve.area,
            "extra_mm": c,
            "rpm": n,
            "upper_rpm": top,
            "pa": pa,
            "upper_pa": hi,
            "reason": reason,
            "screen102_rpm": screens[102][0] if cap else None,
            "screen075_rpm": screens[75][0] if cap else None,
        }
        op = None if pa is None else steady(bearing, motor, hz, n)
        if pa is not None and (not op or op["rms_A"] > limit + 1e-7):
            raise ArithmeticError("Steady point violates drive envelope")
        pt = curve(n)
        row.update(
            {
                "thrust_N": pt.thrust if op else None,
                "aero_mNm": pt.torque if op else None,
                "extra_mNm": pt.thrust * c if op else None,
                "extra_W": pt.thrust * c * pi * n / 30000 if op else None,
            }
        )
        for q in ("duty", "mean_A", "rms_A", "peak_A", "copper_W", "bus_W"):
            row[q] = op[q] if op else None
        if op and not isclose(
            op["mean_A"],
            motor.drag_A + (pt.torque + pt.thrust * c) / motor.k,
            abs_tol=1e-8,
        ):
            raise ArithmeticError("Inconsistent torque balance")
        yield row


def compare(root, codes):
    if (
        not codes
        or len(set(codes)) != len(codes)
        or any(not k.isalnum() for k in codes)
    ):
        raise ValueError("Supply distinct rotor codes")
    folder = root / "Moving/Families"
    table = moving_table(root)
    groups = {
        102: data(folder / "mounted_nodes.csv"),
        75: data(folder / "mounted_fine_nodes.csv"),
    }
    curves = {k: make_curve(samples(table, k), AREA) for k in codes}
    bounds = {k: caps(groups, k) for k in codes}
    motor = Motor()
    full = []
    for hz in FREQ:
        solve = envelope(motor, hz, LIMIT)
        previous = {}
        for c in EFFECTIVE_MM:
            rows = {}
            for k in codes:
                for row in conditions(curves[k], bounds[k], motor, hz, c, solve):
                    key = row["screen"], k
                    if row["rpm"] > previous.get(key, float("inf")) + 0.11:
                        raise ArithmeticError(
                            "Increasing friction cannot raise the speed ceiling"
                        )
                    previous[key] = row["rpm"]
                    rows.setdefault(row["screen"], []).append({"geometry": k, **row})
            for group in rows.values():
                full.extend(ranking(group))
    save(folder / "loaded_drive.csv", full)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("codes", nargs="+")
    compare(**vars(parser.parse_args()))
