"""Propagate each direct CFD load to winding RMS at that speed only.

The locally available shaft torque is computed without rescaling a fan map.
This test does not establish a traversable acceleration path, safety, or
bounds on the actual torque under uncertain geometry and bearing preload.
"""

import argparse
from dataclasses import replace
from functools import lru_cache
from itertools import product
from math import isclose
from pathlib import Path

from axial_drag import EFFECTIVE_MM, FREQ
from contact_gap import data
from electrical import LIMIT, save
from supply import BATT
from tolerance import INDUCTANCE
from winding import Motor, at_speed, under_limit


@lru_cache(maxsize=512)
def available(m, hz, rpm):
    if min(hz, rpm) <= 0:
        raise ValueError("Positive carrier and rotor speed required")
    wave = under_limit(m, hz, rpm, LIMIT)
    return m.k * (wave.mean_A - m.drag_A)


def local(m, hz, rpm, aero, force, c):
    if min(aero, force) <= 0 or c < 0:
        raise ValueError("Positive torque and thrust and nonnegative friction required")
    torque = available(m, hz, rpm)
    needed = aero + c * force
    extra = torque - needed
    w = at_speed(m, hz, rpm, needed)
    if w is not None:
        if (
            abs(w.power_balance(m, rpm)) > 1.0e-8
            or not isclose(m.k * (w.mean_A - m.drag_A), needed, abs_tol=1e-8)
            or (abs(extra) > 1e-8 and (extra < 0) != (w.rms_A > LIMIT))
        ):
            raise ArithmeticError("Inconsistent local torque and RMS tests")
    elif extra > 1.0e-8:
        raise ArithmeticError("Missing equilibrium below available torque")
    return {
        "V": m.bus_V,
        "L_uH": m.inductance_uH,
        "hz": hz,
        "limit_A": LIMIT,
        "extra_mm": c,
        "aero_mNm": aero,
        "thrust_N": force,
        "needed_mNm": needed,
        "available_mNm": torque,
        "margin_mNm": extra,
        "max_local_c_mm": (torque - aero) / force,
        "duty": w.duty if w else None,
        "mean_A": w.mean_A if w else None,
        "rms_A": w.rms_A if w else None,
        "peak_A": w.peak_A if w else None,
        "copper_W": w.copper_W if w else None,
        "state": "voltage" if not w else "over" if w.rms_A > LIMIT else "within",
    }


def direct(root):
    f = root / "Moving"
    for r in data(f / "Families/resolution_candidates.csv"):
        yield (
            r["geometry"],
            r["case"],
            r["test"],
            float(r["rpm"]),
            float(r["flow_L_min"]),
            float(r["suction_Pa"]),
            float(r["torque_mNm"]),
            float(r["thrust_N"]),
            float(r["rms_A"]),
        )
    p = f / "OperatingPoints"
    currents = {
        r["case"]: float(r["rms_A"])
        for r in data(p / "current_check.csv")
        if float(r["hz"]) == 100000
    }
    for r in data(p / "flow_check.csv"):
        yield (
            "W011",
            r["case"],
            r["point"] + r["stage"],
            float(r["rpm"]),
            float(r["specified_L_min"]),
            float(r["direct_Pa"]),
            float(r["direct_mNm"]),
            float(r["direct_N"]),
            currents[r["case"]],
        )


def study(root):
    points = list(direct(root))
    if len({r[1] for r in points}) != 31 or len(points) != 31:
        raise ValueError("Expected 23 matched comparisons and 8 direct W011 cases")
    out = []
    for code, key, test, n, q, p, t, f, ref in points:
        if not isclose(
            local(Motor(), 100000, n, t, f, 0)["rms_A"], ref, abs_tol=1.0e-8
        ):
            raise ArithmeticError("Nominal current does not match source table")
        for v, L, hz, c in product(BATT, INDUCTANCE, FREQ, EFFECTIVE_MM):
            m = replace(Motor(), bus_V=v, inductance_uH=L)
            out.append(
                dict(
                    geometry=code,
                    case=key,
                    test=test,
                    rpm=n,
                    flow_L_min=q,
                    pressure_Pa=p,
                    **local(m, hz, n, t, f, c),
                )
            )
    save(root / "Moving/Families/torque_margin.csv", out)
    print(len(points), "loads,", len(out), "fixed speed comparisons")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    study(**vars(p.parse_args()))
