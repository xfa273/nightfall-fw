"""Compare pressure maxima and the heating trade-off a little below them.

For each current limit, frequency and mechanical assumption, maximize
pressure across the available maps. For an additional equal-pressure
comparison, independently regulate each eligible rotor to 98% of that
pressure. This comparison fraction is adjustable, not a model-error bound.
The electrical supremum may only be approached asymptotically. Nodes at
32 through 73 krpm use a fixed pressure-load prescription and a bore
without mechanical interference. Temperature and speed ratings are unknown.
"""

import argparse
from itertools import product
from math import isclose
from pathlib import Path

from contact_gap import data
from electrical import AREA, HZ, LIMIT, save
from mounted_sweep import BRACKETS, select_mount
from operating import best, steady
from ranking import make_curve, moving_table, samples
from winding import Motor

LEVELS = (0.35, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, LIMIT, 0.99)
CARRIERS = (HZ[0], 20000, 50000, 100000, 200000)
RESERVE = 0.10


def point(curve, drive, hz, cap=None, reason=None, node=None):
    """Bound speed with a first crossing before interpolating a pressure."""
    if drive is None:
        return None
    if cap is not None:
        if cap < curve.speeds[0] or (node is not None and drive["rpm"] < node.n[0]):
            return None
        if cap < drive["rpm"]:
            value = steady(curve, Motor(), hz, cap)
            if value is None:
                raise ArithmeticError("Speed below the drive limit is unavailable")
            return {"active": reason, **value}
    return drive


def possibilities(curve, mounts, hz, limit, bins):
    try:
        drive = best(curve, Motor(), hz, limit, bins=bins)
    except ValueError as e:
        if "No reachable point" not in str(e):
            raise
        drive = None
    yield "electrical", drive
    yield "fixed50k", point(curve, drive, hz, 50000, "speed")
    for br, node in mounts.items():
        for stress in (8, 10, 12):
            cap, which = node.first_boundary(RESERVE, stress)
            value = point(curve, drive, hz, cap, which, node) if cap else None
            if value is not None:
                check = node(value["rpm"])
                if (
                    check["stress_MPa"] > stress + 1e-6
                    or min(check[q] for q in ("floor_mm", "side_mm", "top_to_pad_mm"))
                    < RESERVE - 1.0e-7
                ):
                    raise ArithmeticError("Invalid mechanical interpolation")
            yield f"{br}_{stress}", value


def offer(group, curves, hz, limit, fraction, min_rpm=0):
    if not group or group.keys() != curves.keys() or not 0 < fraction < 1:
        raise ValueError("Supply matching rotors and a fraction between zero and one")
    if any(a and a["rms_A"] > limit + 1.0e-7 for a in group.values()):
        raise ArithmeticError("Exceeded winding current")
    valid = [k for k, d in group.items() if d is not None]
    winner = min(
        valid, key=lambda k: (-group[k]["pa"], group[k]["copper_W"], k), default=None
    )
    results = {}
    if winner:
        goal = group[winner]["pa"] * fraction
        for k in valid:
            c = curves[k]
            if c.knots[0].pa > goal or group[k]["pa"] < goal:
                continue
            n = c.speed_at(goal)
            if n < min_rpm:
                continue
            v = steady(c, Motor(), hz, n)
            if not (
                v
                and isclose(v["pa"], goal, abs_tol=1.0e-5)
                and n <= group[k]["rpm"] + 1.0e-4
                and v["rms_A"] <= limit + 1.0e-7
            ):
                raise ArithmeticError("Cannot reach requested equal pressure")
            results[k] = v
    return winner, results


def summary(hz, limit, screen, group, curves, fraction):
    winner, offers = offer(
        group, curves, hz, limit, fraction, 32000 if screen.startswith("br") else 0
    )
    cold = min(offers, key=lambda k: (offers[k]["copper_W"], k), default=None)
    slow = min(offers, key=lambda k: (offers[k]["rpm"], k), default=None)
    common = {
        "hz": hz,
        "ceiling_A": limit,
        "screen": screen,
        "CdA_mm2": AREA,
        "fraction": fraction,
        "considered": len(group),
        "in_range": sum(x is not None for x in group.values()),
        "eligible": len(offers),
    }
    out = dict(common)
    for k, label, options in [
        (winner, "maximum", group),
        (winner, "reduced", offers),
        (cold, "min_loss", offers),
        (slow, "low_speed", offers),
    ]:
        val = options.get(k, {})
        out[label + "_geometry"] = k if val else None
        for col in ("pa", "rpm", "rms_A", "copper_W", "bus_W"):
            out[label + "_" + col] = val.get(col)
    out["maximum_reason"] = group[winner]["active"] if winner else None
    rows = []
    for k, value in group.items():
        info = common.copy()
        info.update(geometry=k, active=value["active"] if value else "outside_screen")
        for name, opt in [("max_", value), ("equal_", offers.get(k))]:
            for col in ("pa", "rpm", "rms_A", "copper_W", "bus_W", "duty"):
                info[name + col] = opt[col] if opt else None
        rows.append(info)
    return out, rows


def compare(root, codes, fraction=0.98, bins=550):
    if (
        not codes
        or not all(k.isalnum() for k in codes)
        or len(codes) != len(set(codes))
    ):
        raise ValueError("Supply non-repeating rotor codes")
    folder = root / "Moving/Families"
    nodes = data(folder / "mounted_nodes.csv")
    table = moving_table(root)
    maps = {k: make_curve(samples(table, k), AREA) for k in codes}
    structure = {k: {br: select_mount(nodes, k, br) for br in BRACKETS} for k in codes}
    full = []
    bests = []
    for hz, limit in product(CARRIERS, LEVELS):
        groups = {}
        for k, c in maps.items():
            for mode, op in possibilities(c, structure[k], hz, limit, bins):
                groups.setdefault(mode, {})[k] = op
        for mode, group in groups.items():
            out, rows = summary(hz, limit, mode, group, maps, fraction)
            full.extend(rows)
            bests.append(out)
    save(folder / "choice.csv", bests)
    save(folder / "choice_points.csv", full)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    p.add_argument("--bins", type=int, default=550)
    p.add_argument("--fraction", type=float, default=0.98)
    compare(**vars(p.parse_args()))
