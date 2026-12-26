"""Compare rotors using the same motor, electrical and skirt cases at each goal.

Use a bound on the largest balancing RMS along the speed path. This screen
assumes ideal continuous adjustment of the duty and known motor parameters.
It cannot certify a real ramp, a mechanical speed or the duration of a run.
"""

import argparse
from collections import Counter
from dataclasses import replace
from itertools import product
from math import isclose
from pathlib import Path

from electrical import HZ, LIMIT, REFERENCE_PA, save
from operating import steady
from ranking import make_curve, moving_table, samples
from ripple import trace_bound
from tolerance import INDUCTANCE, combinations

FREQUENCIES = (HZ[0], 20000, 50000, 100000, 200000)
GOALS = (REFERENCE_PA, 3000.0, 3500.0)
STATES = ("under", "over", "near", "voltage", "map")


def settings():
    """Repeat the same motor settings for every complete CFD map."""
    for (motor, area), coil in product(combinations(), INDUCTANCE):
        yield replace(motor, inductance_uH=coil), area


def demand(curve, motor, hz, pa, cap=LIMIT):
    """Evaluate a steady target and the path to it. Never use air extrapolation."""
    if min(pa, hz, cap) <= 0:
        raise ValueError("Positive pressure, frequency and current required")
    rec = dict.fromkeys(
        (
            "target_rpm",
            "holding_rms_A",
            "copper_W",
            "input_W",
            "path_lower_A",
            "path_upper_A",
        )
    )
    if not curve.knots[0].pa <= pa <= curve.knots[-1].pa:
        return {"status": "map", **rec}
    n = curve.speed_at(pa)
    rec["target_rpm"] = n
    held = steady(curve, motor, hz, n)
    if held is None:
        return {"status": "voltage", **rec}
    if not isclose(held["pa"], pa, abs_tol=1.0e-6):
        raise ArithmeticError("Pressure interpolation changed the demand")
    peak = trace_bound(curve, motor, hz, n, tol_A=2.0e-5, decision=cap)
    if peak.rms_A + 1e-8 < held["rms_A"]:
        raise ArithmeticError("Final current missing from path")
    rec.update(
        holding_rms_A=held["rms_A"],
        copper_W=held["copper_W"],
        input_W=held["bus_W"],
        path_lower_A=peak.rms_A,
        path_upper_A=peak.upper_A,
    )
    state = "under" if peak.upper_A <= cap else "over" if peak.rms_A > cap else "near"
    return {"status": state, **rec}


def summarize(test, ref, cap=LIMIT):
    """Only compare power where both meet the electrical screen."""
    if not test or test.keys() != ref.keys():
        raise ValueError("Need identical, nonempty parameter sets")
    status = Counter(r["status"] for r in test.values())
    if not status.keys() <= set(STATES):
        raise ValueError("Unexpected status")
    ok = {i for i, r in test.items() if r["status"] == "under"}
    other = {i for i, r in ref.items() if r["status"] == "under"}
    shared = ok & other
    record = {
        "n": len(test),
        **{k: status[k] for k in STATES},
        "endpoint_only": sum(
            1
            for r in test.values()
            if r["status"] == "over" and r["holding_rms_A"] <= cap
        ),
        "ref_only": len(other - ok),
        "test_only": len(ok - other),
        "both": len(shared),
        "neither": len(test) - len(ok | other),
        "max_holding_A_if_under": max(
            (test[i]["holding_rms_A"] for i in ok), default=None
        ),
        "max_copper_W_if_under": max((test[i]["copper_W"] for i in ok), default=None),
    }
    for key, short in [("copper_W", "copper"), ("input_W", "input")]:
        ratios = [100 * (1 - test[i][key] / ref[i][key]) for i in shared]
        record.update(
            {
                short + "_saving_min_pct": min(ratios, default=None),
                short + "_saving_max_pct": max(ratios, default=None),
                short + "_lower": sum(x > 1e-6 for x in ratios),
                short + "_higher": sum(x < -1e-6 for x in ratios),
            }
        )
    return record


def sweep(curves, params, hz, pa):
    """Evaluate each parameter tuple once within the requested geometry."""
    results = {}
    for m, a in params:
        if (m, a) in results or not isclose(curves[a].area, a):
            raise ValueError("Duplicated motor or incorrect skirt")
        results[m, a] = demand(curves[a], m, hz, pa)
    return results


def analyze(root, codes, *, ref="C140", output=None):
    if (
        not codes
        or len(codes) != len(set(codes))
        or not all(c.isalnum() for c in [ref, *codes])
    ):
        raise ValueError("Check rotor names")
    folder = output if output else root / "Moving/Families"
    table = moving_table(root)
    params = list(settings())
    maps = {}
    for code in dict.fromkeys([ref, *codes]):
        points = samples(table, code)
        maps[code] = {a: make_curve(points, a) for a in sorted({a for _, a in params})}
    overview = []
    details = []
    for hz, pa in product(FREQUENCIES, GOALS):
        baseline = sweep(maps[ref], params, hz, pa)
        for k in codes:
            data = baseline if k == ref else sweep(maps[k], params, hz, pa)
            key = {
                "geometry": k,
                "reference": ref,
                "target_Pa": pa,
                "Hz": hz,
                "cap_A": LIMIT,
            }
            overview.append({**key, **summarize(data, baseline)})
            for (m, a), row in data.items():
                details.append(
                    {
                        **key,
                        "V": m.bus_V,
                        "k_mNm_A": m.k,
                        "R_ohm": m.resistance,
                        "L_uH": m.inductance_uH,
                        "drag_A": m.drag_A,
                        "brush_V": m.brush_V,
                        "CdA_mm2": a,
                        **row,
                    }
                )
        print(hz, pa, len(details), flush=True)
    save(folder / "paired_demand.csv", overview)
    save(folder / "paired_cases.csv", details)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    p.add_argument("--ref", default="C140")
    p.add_argument("--output", type=Path)
    analyze(**vars(p.parse_args()))
