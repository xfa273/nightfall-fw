"""Extend the W011 validation points to 16 turns at the same speed and flow.

Time histories are correlated. The spread across successive turns describes
the calculation only. The motor model is applied to mean torque in each
window, without treating fast CFD torque fluctuations as winding current.
"""

import argparse
import json
from math import isclose
from pathlib import Path

from electrical import AREA, save
from housing import late_window
from local_pwm import TESTS
from operating import Air, flow, force_gf
from operating_checks import drive
from selection import read
from settling import METRICS, compare, read_turns
from winding import Motor, at_speed

EXTENDED = {k: v for k, v in TESTS.items() if k.startswith("DWP")}


def trial(short, long, gap, turns):
    earlier = Air.from_csv(short)
    diagnostics = compare(short, long, turns)
    avg, spread = late_window(long, turns[long["case"]])
    later = Air.from_csv(avg)
    if not (earlier.rpm == later.rpm and earlier.q == later.q and 0 < gap < 0.7):
        raise ValueError("Mismatched speed, flow or installation")
    peak = max(diagnostics["max_repeat_pct_" + k] for k in METRICS)
    if peak > 0.001:
        raise ArithmeticError(
            "The shared initial four turns differ by more than 0.001 percent"
        )
    out = {
        "case": short["case"],
        "extended_case": long["case"],
        "rpm": later.rpm,
        "build_gap_mm": gap,
        "flow_L_min": later.q,
        "max_repeat_pct": peak,
        "first_rev": 9,
        "last_rev": 16,
        "earlier_pressure_Pa": earlier.pa,
        "late_pressure_Pa": later.pa,
        "late_30cm2_gf": force_gf(later.pa),
        "late_torque_mNm": later.torque,
        "late_thrust_N": later.thrust,
        "late_leak_minus_specified_L_min": flow(AREA, later.pa) - later.q,
        "change_Pa_pct": 100 * (later.pa / earlier.pa - 1),
        "change_mNm_pct": 100 * (later.torque / earlier.torque - 1),
        "last_two_vs_late_Pa_pct": 100 * (float(long["suction_Pa"]) / later.pa - 1),
        **spread,
    }
    for f in (100000, 200000):
        lo, hi = (drive(pt, f) for pt in (earlier, later))
        tag = str(f // 1000) + "k"
        out["earlier_" + tag + "_rms_A"] = lo["rms_A"]
        out["late_" + tag + "_rms_A"] = hi["rms_A"]
        out["late_" + tag + "_copper_W"] = hi["copper_W"]
        for c in (0, 0.05):
            wave = at_speed(
                Motor(bus_V=12.6, inductance_uH=5.0),
                f,
                later.rpm,
                later.torque + c * later.thrust,
            )
            out[f"late_{tag}_12V6_5uH_c{round(c * 1000):03d}_rms_A"] = (
                wave.rms_A if wave else None
            )
    if not isclose(
        out["earlier_100k_rms_A"], diagnostics["rev3_4_rms_A"], abs_tol=2e-5
    ):
        raise ArithmeticError("Check the short mean winding demand")
    return out


def study(root):
    d = root / "Moving"
    index = json.loads((root / "cases.json").read_text())
    rows = read(d / "transient.csv")
    turns = read_turns(d)
    output = []
    for k, (n, gap) in EXTENDED.items():
        base = k[1:]
        long = "More" + base
        meta = index["flow"][base]
        short = index["moving"][k]
        if not (
            meta["assembly_gap"] == gap
            and meta["nominal_key"] == "W011"
            and meta["rpm"] == n == float(rows[k]["rpm"])
            and short["source"] == base
            and short["spr"] == 1260
            and short["time_scheme"] == "backward"
            and short["revs"] == 4
            and index["moving"][long] == dict(short, revs=16)
        ):
            raise ValueError("Wrong paired W011 trial " + k)
        output.append(trial(rows[k], rows[long], gap, turns))
    save(d / "Placement/late.csv", output)
    print(len(output), "W011 histories matched over the initial four turns")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    study(**vars(ap.parse_args()))
