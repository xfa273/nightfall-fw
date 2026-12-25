"""Compare aligned short and extended time histories for moving-grid CFD.

Both runs must start from the same MRF case. Output repeatability over the
shared four turns and sensitivity to averaging later in the calculation.
This measures temporal drift of the CFD model, not error relative to a fan.
"""

import argparse
import csv
import json
from collections import defaultdict
from math import isclose, isfinite
from pathlib import Path
from statistics import fmean

from electrical import save
from ranking import moving_table
from selection import read
from winding import Motor, at_speed

METRICS = ("suction_Pa", "torque_mNm", "axial_N")


def values(records, n, field):
    if (
        len(records) != n
        or sorted(int(r["rev"]) for r in records) != list(range(1, n + 1))
        or any(int(r["samples"]) != 252 for r in records)
    ):
        raise ValueError("Incomplete per-turn data")
    sign = -1 if field == "axial_N" else 1
    a = [float(r[field]) for r in sorted(records, key=lambda q: int(q["rev"]))]
    if not all(isfinite(v) and sign * v > 0 for v in a):
        raise ValueError("Unexpected load history")
    return a


def compare(short, long, turns):
    if (
        any(
            str(short[k]) != str(long[k])
            for k in (
                "cells",
                "rpm",
                "flow_L_min",
                "vanes",
                "dt_s",
                "zone",
                "time_scheme",
            )
        )
        or short["zone"] != "rotating_grid"
    ):
        raise ValueError("Different operating conditions")
    row = {
        "short": short["case"],
        "extended": long["case"],
        "rpm": float(long["rpm"]),
        "flow_L_min": float(long["flow_L_min"]),
    }
    for field in METRICS:
        a = values(turns[short["case"]], 4, field)
        b = values(turns[long["case"]], 16, field)
        early = fmean(a[-2:])
        late = fmean(b[-2:])
        if not isclose(early, float(short[field]), rel_tol=2e-5) or not isclose(
            late, float(long[field]), rel_tol=2e-5
        ):
            raise ArithmeticError("Time average and exported data disagree")
        row.update(
            {
                "rev3_4_" + field: early,
                "rev15_16_" + field: late,
                "max_repeat_pct_" + field: 100
                * max(abs(x / y - 1) for x, y in zip(b[:4], a, strict=True)),
                "change_pct_" + field: 100 * (late / early - 1),
                "last_four_pct_" + field: 100 * (late / fmean(b[-4:-2]) - 1),
                "range_last_four_pct_" + field: 100
                * (max(b[-4:]) - min(b[-4:]))
                / abs(fmean(b[-4:])),
            }
        )
    motor = Motor()
    for phase in ("rev3_4", "rev15_16"):
        p = at_speed(motor, 1.0e5, row["rpm"], row[phase + "_torque_mNm"])
        row[phase + "_rms_A"] = p.rms_A if p else None
    return row


def read_turns(d):
    turns = defaultdict(list)
    with (d / "per_revolution.csv").open(encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            turns[r["case"]].append(r)
    return turns


def study(analysis):
    d = analysis / "Moving"
    cases = json.loads((analysis / "cases.json").read_text())["moving"]
    normal = moving_table(analysis)
    rec = read(d / "transient.csv")
    turns = read_turns(d)
    comparisons = []
    for k, spec in sorted(cases.items()):
        if not k.startswith(("MoreN", "MoreSleeve")):
            continue
        source = spec["source"]
        if (
            k != "More" + source
            or spec["spr"] != 1260
            or spec["revs"] != 16
            or spec["time_scheme"] != "backward"
        ):
            raise ValueError(k + " does not belong to the extended study")
        comparisons.append({"source": source, **compare(normal[source], rec[k], turns)})
    if not comparisons:
        raise ValueError("Missing extended series")
    save(d / "temporal_drift.csv", comparisons)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    study(ap.parse_args().analysis)
