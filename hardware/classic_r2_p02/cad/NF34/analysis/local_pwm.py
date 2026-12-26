"""Local PWM ripple and switching loss at directly solved W011 loads.

Do not splice the prescribed-flow and installation trials into a speed map.
These calculations say nothing about run-up, the actual motor inductance,
the switching waveform or safe operation. Use ripple.py for the speed path.
"""

import argparse
import json
from dataclasses import replace
from itertools import product
from math import isclose, sqrt
from pathlib import Path

from axial_drag import EFFECTIVE_MM
from electrical import LIMIT, save
from operating import Air
from operating_checks import CARRIERS
from selection import read
from supply import BATT
from tolerance import INDUCTANCE, edges
from winding import Motor, at_speed

TESTS = {
    "DWPLiftB": (32971, 0.30),
    "DWPHeatB": (49866, 0.30),
    "DWPHeatG25B": (49866, 0.25),
    "MoveW011R54B": (54000, 0.30),
    "DWP55Gap30B": (55000, 0.30),
    "DWP55Gap25B": (55000, 0.25),
    "DCadW55G30Ref": (55000, 0.30),
    "DCadW55G25": (55000, 0.25),
}


def loads(root):
    cfg = json.loads((root / "cases.json").read_text())
    grids = {f: read(root / f / "Moving/transient.csv") for f in ("", "Tetra")}
    for key, (n, g) in TESTS.items():
        tet = key.startswith("DCad")
        source = cfg["moving_tetra" if tet else "moving"][key]["source"]
        meta = cfg["tetra" if tet else "flow"][source]
        row = grids["Tetra" if tet else ""][key]
        p = Air.from_csv(row)
        if not (
            meta["nominal_key"] == "W011"
            and meta["assembly_gap"] == g
            and meta["rpm"] == n == p.rpm
            and meta.get("annulus", False) == key.startswith("Move")
            and float(format(meta["q"], ".7g")) == p.q
            and min(p.torque, p.thrust, p.pa) > 0
            and (not tet or meta["steps"] == 400)
        ):
            raise ValueError("Unmatched direct load " + key)
        yield key, g, p


def local_cross(m, n, torque, limit):
    """Bracket f[Hz] L[H] by the local RMS crossing at a fixed torque.

    Assume ripple decreases with fL. Also check the four winding hypotheses
    at all five frequencies against the returned comparison threshold.
    """
    if min(n, torque, limit) <= 0:
        raise ValueError("Positive speed, torque and current required")
    need = torque / m.k + m.drag_A

    def check(x):
        wave = at_speed(m, 1e6 * x / m.inductance_uH, n, torque)
        if wave is None:
            return None
        if not isclose(wave.mean_A, need, abs_tol=2e-8):
            raise ArithmeticError("Torque mismatch")
        return wave.rms_A <= limit

    lo, hi = 1e-4, 100.0
    if check(lo) is None:
        return "voltage", None, None
    if need >= limit:
        return "mean", None, None
    if check(lo):
        return "below_grid", 0.0, lo
    if not check(hi):
        return "above_grid", hi, None
    for _ in range(26):
        v = sqrt(lo * hi)
        if check(v):
            hi = v
        else:
            lo = v
    if check(lo) or not check(hi) or hi - lo > hi * 3e-7:
        raise ArithmeticError("Unresolved local crossing")
    return "crossing", lo, hi


def power(m, n, torque, freq):
    w = at_speed(m, freq, n, torque)
    if w is None:
        return None
    if abs(w.power_balance(m, n)) > 1e-8:
        raise ArithmeticError("Check power balance")
    meta = {"V": m.bus_V, "L_uH": m.inductance_uH, "hz": freq, "diode_V": m.diode_V}
    point = dict(**w.report(m, n), **meta)
    slope = edges(point, 1.0)["estimated_edge_W"]
    return {**point, "overlap_W_per_us": slope}


def overlap(a, b):
    """Equal rise/fall times, same torque and winding, with no duty correction."""
    if not (
        all(a[q] == b[q] for q in ("V", "L_uH", "rpm", "diode_V"))
        and a["hz"] == 100000
        and b["hz"] == 200000
        and isclose(a["mean_A"], b["mean_A"], abs_tol=1e-8)
    ):
        raise ValueError("Use matched 100 and 200 kHz points")
    delta = b["overlap_W_per_us"] - a["overlap_W_per_us"]
    time = (a["bus_W"] - b["bus_W"]) / delta if delta else None
    out = {"L_uH": a["L_uH"], "crossover_each_us": time if time and time > 0 else None}
    for row, label in ((a, "100k"), (b, "200k")):
        for key in ("rms_A", "peak_A", "copper_W", "bus_W", "overlap_W_per_us"):
            out[label + "_" + key] = row[key]
        for ns in (300, 600):
            out[f"{label}_with_{ns}ns_W"] = (
                row["bus_W"] + row["overlap_W_per_us"] * ns / 1000
            )
    return out


def analyze(key, gap, p, m, extra):
    torque = p.torque + p.thrust * extra
    common = {
        "case": key,
        "build_gap_mm": gap,
        "rpm": p.rpm,
        "flow_L_min": p.q,
        "pressure_Pa": p.pa,
        "V": m.bus_V,
        "extra_mm": extra,
        "needed_mNm": torque,
        "mean_A": torque / m.k + m.drag_A,
    }
    limits, losses = [], []
    grid = {
        (L, f): power(replace(m, inductance_uH=L), p.rpm, torque, f)
        for L, f in product(INDUCTANCE, CARRIERS)
    }
    for limit in (LIMIT, 1.0):
        status, low, high = local_cross(m, p.rpm, torque, limit)
        for (L, f), v in grid.items():
            if (v is None) != (status == "voltage"):
                raise ArithmeticError("Inconsistent required voltage")
            if v is None:
                continue
            if (low is not None and L * f * 1e-6 <= low and v["rms_A"] <= limit) or (
                high is not None and L * f * 1e-6 >= high and v["rms_A"] > limit
            ):
                raise ArithmeticError(
                    "Check the local ripple threshold against direct cases"
                )
        limits.append(
            {
                **common,
                "limit_A": limit,
                "status": status,
                "low_fL_ohm": low,
                "high_fL_ohm": high,
                **{
                    f"L_uH_at_{round(f)}Hz": 1e6 * high / f if high else None
                    for f in CARRIERS
                },
            }
        )
    for L in INDUCTANCE:
        a, b = (grid[L, f] for f in (100000, 200000))
        if a is not None:
            losses.append({**common, **overlap(a, b)})
    return limits, losses


def study(root):
    folder = root / "Moving/Placement"
    limits, losses = [], []
    for k, g, p in loads(root):
        for V, c in product(BATT, EFFECTIVE_MM):
            r, s = analyze(k, g, p, replace(Motor(), bus_V=V), c)
            limits.extend(r)
            losses.extend(s)
    save(folder / "local_inductance.csv", limits)
    save(folder / "switching.csv", losses)
    print(len(limits), "local thresholds and", len(losses), "100/200 kHz comparisons")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    study(**vars(ap.parse_args()))
