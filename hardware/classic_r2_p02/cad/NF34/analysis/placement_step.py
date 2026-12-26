"""Test the W011 installation-height effect with a second CAD-based mesh.

Flow and speed are held common. The result is a prescribed-flow check of
the initial displacement, independent of the more tightly coupled pass B.
"""

import argparse
import json
from math import isclose, pi
from pathlib import Path

from electrical import AREA, save
from operating import Air, flow
from operating_checks import drive
from placement import powered
from selection import read


def check_models(index, suffix):
    """The same sector, load, flow and displacement must feed both models."""
    a = "WP55Gap" + suffix + "A"
    b = "CadW55G" + suffix + ("Ref" if suffix == "30" else "")
    src = index["flow"][a]
    step = index["tetra"][b]
    if not (
        src["nominal_key"] == "W011"
        and src["assembly_gap"] == int(suffix) / 100
        and src["rpm"] == 55000
        and src["spr"] == 1050
        and src["revs"] == 5
        and src["field"] == "NLANW011R54h75n540"
        and step
        == dict(
            src,
            source=a,
            steps=400,
            phase_deg=0.0,
            convection="upwind",
            spr=4600,
            tet_mm=0.205,
            mpi_ranks=1,
            revs=4,
        )
    ):
        raise ValueError("Different inputs between baseline and STEP")
    for label, base, turns in (("moving", a, 1260), ("moving_tetra", b, 4600)):
        case = index[label]["D" + base]
        if not (
            case["spr"] == turns
            and case["time_scheme"] == "backward"
            and case["source"] == base
            and case["revs"] == 4
        ):
            raise ValueError("Unexpected continuation conditions")
    return src, "D" + a, "D" + b


def same_height_inputs(ref, lower):
    a, b = (dict(s) for s in (ref, lower))
    for key in ("assembly_gap", "gap", "roof", "hub_top"):
        if not isclose(a.pop(key) - b.pop(key), 0.05, abs_tol=5.1e-7):
            raise ValueError("Unexpected shift of the rotor or housing")
    if a != b:
        raise ValueError("Other conditions must remain unchanged across positions")


def compare(rows, meta):
    ref = rows["structured", "30"]
    for scheme, suffix in (
        ("structured", "30"),
        ("structured", "25"),
        ("step205", "30"),
        ("step205", "25"),
    ):
        row = rows[scheme, suffix]
        p = Air.from_csv(row)
        base = Air.from_csv(rows[scheme, "30"])
        same = Air.from_csv(rows["structured", suffix])
        s = meta[suffix]
        spr = 4600 if scheme == "step205" else 1260
        if not (
            p.rpm == float(ref["rpm"]) == s["rpm"] == 55000
            and p.q == float(ref["flow_L_min"]) == float(format(s["q"], ".7g"))
            and int(row["periodic_multiplier"]) == int(row["vanes"]) == 14
            and row["zone"] == "rotating_grid"
            and isclose(float(row["gap_mm"]), s["gap"], abs_tol=5.1e-7)
            and int(row["steps"]) == 4 * spr
            and isclose(spr * p.rpm * float(row["dt_s"]), 60, rel_tol=1e-6)
            and min(p.thrust, p.torque, p.pa) > 0
        ):
            raise ValueError("Wrong or unmatched operating point")
        e = drive(p, 100000)
        yield {
            "case": row["case"],
            "model": scheme,
            "rpm": p.rpm,
            "flow_L_min": s["q"],
            "build_gap_mm": s["assembly_gap"],
            "cells": int(row["cells"]),
            "steps_per_turn": spr,
            "pressure_Pa": p.pa,
            "torque_mNm": p.torque,
            "thrust_N": p.thrust,
            "delta_to_030_Pa": p.pa - base.pa,
            "delta_to_030_mNm": p.torque - base.torque,
            "vs_structured_Pa_pct": 100 * (p.pa / same.pa - 1),
            "vs_structured_mNm_pct": 100 * (p.torque / same.torque - 1),
            "leak_minus_specified_L_min": flow(AREA, p.pa) - s["q"],
            "last_turn_change_Pa": float(row["last_rev_change_Pa"]),
            "last_turn_change_mNm": float(row["last_rev_change_mW"])
            * 30
            / (pi * p.rpm),
            **e,
            "Pa_per_bus_W": p.pa / e["bus_W"],
        }


def initialization(cfg, fixed, moving):
    """Only the length of the preliminary SIMPLE calculation may change."""
    short = "CadW55G30Ref"
    long = "CadW55G30"
    if not (
        cfg["tetra"][short]["steps"] == 400
        and cfg["tetra"][long] == dict(cfg["tetra"][short], steps=1000)
        and cfg["moving_tetra"]["D" + long]
        == dict(cfg["moving_tetra"]["D" + short], source=long)
    ):
        raise ValueError("Mismatched initialization study")
    for scheme, data, prefix in (("MRF", fixed, ""), ("moving", moving, "D")):
        origin = Air.from_csv(data[prefix + short])
        for key in (short, long):
            row = data[prefix + key]
            p = Air.from_csv(row)
            if not (
                p.rpm == origin.rpm == 55000
                and p.q == origin.q
                and int(row["cells"]) == int(data[prefix + short]["cells"])
                and int(row["steps"]) == 18400
                and min(p.pa, p.torque, p.thrust) > 0
            ):
                raise ValueError("Check initialization flow and speed")
            yield {
                "case": prefix + key,
                "model": scheme,
                "steady_steps": cfg["tetra"][key]["steps"],
                "pressure_Pa": p.pa,
                "torque_mNm": p.torque,
                "thrust_N": p.thrust,
                "rms_A_100kHz": drive(p, 100000)["rms_A"],
                "delta_Pa": p.pa - origin.pa,
                "delta_mNm": p.torque - origin.torque,
                "delta_Pa_pct": 100 * (p.pa / origin.pa - 1),
                "delta_mNm_pct": 100 * (p.torque / origin.torque - 1),
                "last_turn_change_Pa": float(row["last_rev_change_Pa"]),
            }


def study(root):
    folder = root / "Moving/Placement"
    cfg = json.loads((root / "cases.json").read_text())
    table = read(root / "Moving/transient.csv")
    step = read(root / "Tetra/Moving/transient.csv")
    rows, meta, amps = {}, {}, []
    for suffix in ("30", "25"):
        src, a, b = check_models(cfg, suffix)
        meta[suffix] = src
        rows["structured", suffix] = table[a]
        rows["step205", suffix] = step[b]
        amps.extend(
            {"case": b, "rpm": src["rpm"], "build_gap_mm": src["assembly_gap"], **v}
            for v in powered(Air.from_csv(step[b]))
        )
    same_height_inputs(meta["30"], meta["25"])
    pairs = list(compare(rows, meta))
    seeds = list(initialization(cfg, read(root / "Tetra/transient.csv"), step))
    save(folder / "initialization.csv", seeds)
    save(folder / "geometry.csv", pairs)
    save(folder / "step_loads.csv", amps)
    print(len(pairs), "matched simulations,", len(amps), "STEP motor conditions")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    study(**vars(parser.parse_args()))
