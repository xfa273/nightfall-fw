"""Compare the paired moving-grid solutions at 54 krpm and 4.27 L/min.

Keep the loading field for each geometry unchanged when varying resolution.
These are differences between calculations, not experimental error bounds.
"""

import argparse
import json
from dataclasses import dataclass, replace
from math import isclose
from pathlib import Path

from electrical import save
from selection import read
from winding import Motor, at_speed

BASE = ("NM150R54", "NC140R54")
DESIGN = ("M150", "C140")


@dataclass(frozen=True)
class Pair:
    test: str
    runs: tuple[str, str]
    steps_per_turn: int
    scale: float = 0.855
    wall_um: int = 0
    tet_mm: float = 0.0


PAIRS = (
    Pair("base", ("ALE54B", "DC140R54"), 1260),
    Pair("half_dt", ("ALE54Fine", "DTestC140Step"), 2520),
    Pair("fine_grid", ("ALE54Mesh", "DTestC140Fine"), 1680, 1.12),
    Pair("wall18", ("ALE54Lo", "DTestC140Layer"), 1740, wall_um=18),
    Pair("wall9", ("DTestM150Layer2", "DTestC140Layer2"), 2280, wall_um=9),
    Pair("wall6", ("DTestM150Layer3", "DTestC140Layer3"), 3060, 1.08, 6),
    Pair("full", ("Move54B", "MoveC140R54B"), 1260),
    Pair("laminar", ("DTestM150Lam", "DTestC140Lam"), 2015),
    Pair("step205", ("DCad54U", "DCadC54"), 4600, tet_mm=0.205),
    Pair("step146", ("DCad54Fine", "DCadC54Fine"), 6650, tet_mm=0.146),
)


def check(pair, index, cases, row):
    return check_case(pair, pair.runs[index], DESIGN[index], cases, row)


def check_case(pair, key, code, cases, row):
    base = f"N{code}R54"
    a, b = ("tetra", "moving_tetra") if pair.tet_mm else ("flow", "moving")
    setup = cases[b][key]
    model = cases[a][setup["source"]]
    ref = cases["flow"][base]
    wall = pair.wall_um / 1000
    full = pair.test == "full"
    expected = dict(ref, scale=pair.scale)
    if wall:
        expected.update(wall_first_mm=wall)
    if full:
        expected.update(mount=True, annulus=True, mpi_ranks=model["mpi_ranks"])
    if pair.tet_mm:
        expected.update(
            tet_mm=pair.tet_mm,
            convection="upwind",
            phase_deg=0.0,
            source=base,
            mpi_ranks=1,
            revs=4,
        )
    # In the half-step check the open rotor restarts from the original MRF field.
    if pair.tet_mm:
        expected["spr"] = pair.steps_per_turn
    elif pair.test == "laminar":
        expected.update(laminar=True, spr=1680, revs=9)
    elif pair.test == "half_dt" and code == "M150":
        expected["spr"] = 1050
    else:
        expected["spr"] = round(pair.steps_per_turn / 1.2)
    if {"nose_depth": 0.60, **model} != {"nose_depth": 0.60, **expected}:
        raise ValueError(
            "Different geometry, preload, mesh or fluid prescription: " + key
        )
    if not (
        row["case"] == key
        and model["nominal_key"] == code
        and int(row["vanes"]) == model["n"] == 14
        and float(row["rpm"]) == model["rpm"] == 54000
        and float(row["flow_L_min"]) == model["q"] == 4.27
        and int(row["periodic_multiplier"]) == (1 if full else 14)
        and setup["time_scheme"] == "backward"
        and setup["spr"] == pair.steps_per_turn
        and setup["revs"] == 4
        and int(row["steps"]) == setup["spr"] * setup["revs"]
        and isclose(float(row["dt_s"]) * 900 * setup["spr"], 1, rel_tol=2e-6)
    ):
        raise ValueError("Mismatched operating point or time scheme: " + key)
    return model["spr"]


def quantities(row):
    p, t = [float(row[k]) for k in ("suction_Pa", "torque_mNm")]
    motor = Motor()
    e = at_speed(motor, 100000, 54000, t)
    if not (p > 0 and t > 0 and e is not None):
        raise ValueError("Check pressure, torque and supply")
    power = e.report(motor, 54000)["bus_W"]
    return {
        "cells": int(row["cells"]),
        "max_Co": float(row["max_Co"]),
        "suction_Pa": p,
        "torque_mNm": t,
        "thrust_N": -float(row["axial_N"]),
        "rms_A": e.rms_A,
        "copper_W": e.copper_W,
        "bus_W": power,
        "Pa_per_bus_W": p / power,
    }


def paired(pair, cases, data, baseline):
    out = {
        "test": pair.test,
        "steps_per_turn": pair.steps_per_turn,
        "wall_input_um": pair.wall_um or None,
        "tet_input_mm": pair.tet_mm or None,
        "hex_scale": None if pair.tet_mm else pair.scale,
        "rpm": 54000,
        "flow_L_min": 4.27,
    }
    metrics = (
        "suction_Pa",
        "torque_mNm",
        "thrust_N",
        "rms_A",
        "copper_W",
        "bus_W",
        "Pa_per_bus_W",
    )
    for i, (code, key) in enumerate(zip(DESIGN, pair.runs, strict=True)):
        row = data[key]
        tag = code + "_"
        out[tag + "case"] = key
        out[tag + "mrf_steps_per_turn"] = check(pair, i, cases, row)
        values = quantities(row)
        out.update({tag + k: v for k, v in values.items()})
        for field in metrics:
            ref = baseline[tag + field] if baseline else values[field]
            out[tag + "vs_base_pct_" + field] = 100 * (values[field] / ref - 1)
    for field in metrics:
        out["ring_vs_open_pct_" + field] = 100 * (
            out["C140_" + field] / out["M150_" + field] - 1
        )
    return out


# Only compare changes for geometries with the same kind of reference.
# Keep the independent STEP surface checks distinct from hex refinement.
EXTRA = {
    "base": ("DW011R54", "DU157R54"),
    "fine_grid": ("DTestW011Fine", "DTestU157Fine"),
    "wall9": ("DTestW011Layer2", "DTestU157Wall9"),
    "laminar": ("DTestW011Lam", "DTestU157Lam"),
    "full": ("MoveW011R54B", "MoveU157R54B"),
    "step205": ("DCadW54", None),
}


def sensitivity(cases, data, tetra, strict=False):
    """Report common-speed results. The STEP set excludes the small rotor."""
    baseline = {}
    for pair in PAIRS:
        if pair.test not in EXTRA:
            continue
        keys = (*pair.runs, *EXTRA[pair.test])
        source = tetra if pair.tet_mm else data
        if not strict and any(k and k not in source for k in keys):
            if pair.test == "base":
                return
            continue
        series = {}
        for code, key in zip((*DESIGN, "W011", "U157"), keys, strict=True):
            if not key:
                continue
            # For the smaller rim the standard radial spacing created a
            # highly skewed face. Only the wall9 grid uses a finer scale.
            setting = (
                replace(pair, scale=0.95)
                if code == "U157" and pair.test == "wall9"
                else pair
            )
            row = source[key]
            init_spr = check_case(setting, key, code, cases, row)
            fields = quantities(row)
            series[code] = dict(
                test=pair.test,
                geometry=code,
                case=key,
                rpm=54000,
                flow_L_min=4.27,
                mrf_steps_per_turn=init_spr,
                steps_per_turn=pair.steps_per_turn,
                hex_scale=setting.scale if not pair.tet_mm else None,
                wall_input_um=pair.wall_um or None,
                tet_input_mm=pair.tet_mm or None,
                **fields,
            )
        if pair.test == "base":
            baseline = series
        for code, entry in series.items():
            for field in (
                "suction_Pa",
                "torque_mNm",
                "thrust_N",
                "rms_A",
                "copper_W",
                "Pa_per_bus_W",
            ):
                for tag, ref in (("base", baseline[code]), ("M150", series["M150"])):
                    entry["vs_" + tag + "_pct_" + field] = 100 * (
                        entry[field] / ref[field] - 1
                    )
            yield entry


def study(analysis, strict=False):
    cases = json.loads((analysis / "cases.json").read_text())
    data = read(analysis / "Moving/transient.csv")
    tetra = read(analysis / "Tetra/Moving/transient.csv")
    rows = []
    for pair in PAIRS:
        source = tetra if pair.tet_mm else data
        if not strict and rows and not set(pair.runs).issubset(source):
            continue
        rows.append(paired(pair, cases, source, rows[0] if rows else None))
    candidates = list(sensitivity(cases, data, tetra, strict))
    if candidates:
        save(analysis / "Moving/Families/resolution_candidates.csv", candidates)
    save(analysis / "Moving/Families/resolution.csv", rows)
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("--strict", action="store_true")
    for row in study(**vars(ap.parse_args())):
        print(
            row["test"],
            *[
                round(row["ring_vs_open_pct_" + k], 2)
                for k in ("suction_Pa", "torque_mNm", "copper_W")
            ],
        )
