"""Compare housings at a common fixed speed and flow with corresponding controls.

Use the same rotor position and pressure-induced displacement for each
accessory and its empty control. Gap rows intentionally translate the rotor.
No row is a prediction at fixed PWM or at a fixed, unknown skirt leakage.
"""

import argparse
import json
from math import isclose
from pathlib import Path
from statistics import fmean

from electrical import save
from selection import read
from settling import METRICS, read_turns, values
from winding import Motor, at_speed


def configurations(whole):
    for k in whole:
        yield "full", "N" + k + "R54", "Whole54" if k == "M150" else "Whole" + k + "R54"
    for k in ("U157", "U135"):
        for h in (132, 432):
            base = f"Sleeve{k}H{h}"
            yield "sleeve", base + "Off", base + "On"
    base = "TestC140"
    yield "hood", base + "Without", base + "Hood"
    for key in ("G22", "G26", "G34", "G40", "Taper45", "Taper80"):
        yield (
            "extension" if key.startswith("Taper") else "gap",
            base + "G30ref" if key in ("G22", "Taper80") else "NC140R54",
            base + key,
        )


def validate(mode, a, b):
    defaults = {"nose_depth": 0.6, "tip_extension": 0.0}
    a, b = (defaults | c for c in (a, b))
    expected = {
        "full": {"mpi_ranks", "mount", "annulus"},
        "sleeve": {"sleeve_solid"},
        "hood": {"hood_solid"},
        "extension": {"tip_extension"},
        "gap": {"gap", "assembly_gap", "hub_top", "roof"},
    }[mode]
    changed = {k for k in a.keys() | b.keys() if a.get(k) != b.get(k)}
    if changed != expected or not (a["q"] == 4.27 and a["rpm"] == 54000):
        raise ValueError(f"Conditions differ outside {mode}: {changed}")
    if mode in ("sleeve", "hood"):
        flag = mode + "_solid"
        if not b[mode] or a[flag] or not b[flag]:
            raise ValueError("Check solid and open states")
    if mode == "full" and not (b["mount"] and b["annulus"] and b["mpi_ranks"] > 1):
        raise ValueError("Full wheel requires the support")
    if mode == "extension" and not (a["tip_extension"] == 0 < b["tip_extension"]):
        raise ValueError("Check tip change")
    if mode == "gap" and not all(
        isclose(b[k] - a[k], b["gap"] - a["gap"], abs_tol=1e-8) for k in expected
    ):
        raise ValueError("Inconsistent shift")


def compare(mode, a, b, x, y):
    validate(mode, a, b)
    record = {
        "study": mode,
        "geometry": a["nominal_key"],
        "control": x["case"],
        "trial": y["case"],
        "rpm": a["rpm"],
        "q_L_min": a["q"],
        "build_gap_mm": b["assembly_gap"],
        "extension_mm": b.get("tip_extension", 0.0),
        "sleeve_height_mm": b["sleeve"][2] if mode == "sleeve" else None,
    }
    for key, meta, r in (("base", a, x), ("test", b, y)):
        mult = 1 if meta.get("annulus") else meta["n"]
        if not (
            float(r["rpm"]) == meta["rpm"]
            and float(r["flow_L_min"]) == meta["q"]
            and int(r["periodic_multiplier"]) == mult
            and int(r["vanes"]) == meta["n"]
        ):
            raise ValueError("Incorrect rate or sector count")
        t = float(r["torque_mNm"])
        p = float(r["suction_Pa"])
        load = at_speed(Motor(), 1e5, meta["rpm"], t)
        if min(t, p) <= 0 or not load:
            raise ValueError("Nonpositive pressure or unreachable balancing torque")
        for field, v in (
            ("Pa", p),
            ("mNm", t),
            ("axial_N", float(r["axial_N"])),
            ("rms_A", load.rms_A),
            ("copper_W", load.copper_W),
            ("Pa_per_mNm", p / t),
        ):
            record[key + "_" + field] = v
    for field in ("Pa", "mNm", "rms_A", "copper_W", "Pa_per_mNm"):
        record["change_pct_" + field] = 100 * (
            record["test_" + field] / record["base_" + field] - 1
        )
    return record


def late_window(row, records):
    """Use turns 9–16 for the taller sleeve. Preserve the last-two-turn check."""
    if not records or any(q["case"] != row["case"] for q in records):
        raise ValueError("Unmatched per-revolution data")
    mean = dict(row)
    spread = {}
    for field in METRICS:
        sequence = values(records, 16, field)
        if not isclose(fmean(sequence[-2:]), float(row[field]), rel_tol=2e-5):
            raise ArithmeticError("Unmatched final two turns")
        late = sequence[-8:]
        mean[field] = fmean(late)
        spread.update(
            {
                "min_" + field: min(late),
                "max_" + field: max(late),
                "drift_pct_" + field: 100 * (fmean(late[-4:]) / fmean(late[:4]) - 1),
            }
        )
    return mean, spread


def extended(flow, continuations, dynamic, turns, base, trial):
    """Summarize long records without treating the eight turns as IID samples."""
    averaged, ranges = [], {}
    for tag, key in (("base_", base), ("test_", trial)):
        name = "More" + key
        meta = continuations[name]
        if not (
            meta["source"] == key
            and meta["spr"] == 1260
            and meta["revs"] == 16
            and meta["time_scheme"] == "backward"
            and flow[key]["sleeve"][2] == 4.32
        ):
            raise ValueError("Unexpected tall-sleeve run " + name)
        avg, spread = late_window(dynamic[name], turns[name])
        averaged.append(avg)
        ranges.update({tag + k: v for k, v in spread.items()})
    return {
        **compare("sleeve", flow[base], flow[trial], *averaged),
        "first_rev": 9,
        "last_rev": 16,
        **ranges,
    }


def study(analysis, whole, strict=False):
    cases = json.loads((analysis / "cases.json").read_text())
    flow = cases["flow"]
    continuations = cases["moving"]
    static = read(analysis / "transient.csv")
    dynamic = read(analysis / "Moving/transient.csv")

    def matching(k):
        names = [
            t
            for t, c in continuations.items()
            if c["source"] == k
            and c["revs"] == 4
            and c["time_scheme"] == "backward"
            and c["spr"] == round(1.2 * flow[k]["spr"])
        ]
        if len(names) != 1:
            raise ValueError(f"Check matching continuation for {k}: {names}")
        return names[0]

    first, second, long = [], [], []
    turns = read_turns(analysis / "Moving")
    for mode, base, trial in configurations(whole):
        if not strict and not all(
            k in static
            and any(
                c["source"] == k and c["revs"] == 4 and c["time_scheme"] == "backward"
                for c in continuations.values()
            )
            for k in (base, trial)
        ):
            continue
        x, y = matching(base), matching(trial)
        if continuations[x]["spr"] != continuations[y]["spr"]:
            raise ValueError(f"Different time increments for {x} and {y}")
        for data, left, right, out in (
            (static, base, trial, first),
            (dynamic, x, y, second),
        ):
            rec = compare(mode, flow[base], flow[trial], data[left], data[right])
            out.append(rec)
        if (
            mode == "sleeve"
            and rec["sleeve_height_mm"] == 4.32
            and (strict or all("More" + k in dynamic for k in (base, trial)))
        ):
            long.append(extended(flow, continuations, dynamic, turns, base, trial))
    if not first or len(first) != len(second):
        raise ValueError("Incomplete housing study")
    save(analysis / "Families/housing.csv", first)
    save(analysis / "Moving/Families/housing.csv", second)
    if strict and len(long) != 2:
        raise ValueError("Missing tall-sleeve histories")
    if long:
        save(analysis / "Moving/Families/housing_extended.csv", long)
    print(len(first), "housing pairs per method,", len(long), "extended pairs")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument(
        "--whole", nargs="+", default=["M150", "C140", "U157", "W011", "C184"]
    )
    ap.add_argument("--strict", action="store_true")
    study(**vars(ap.parse_args()))
