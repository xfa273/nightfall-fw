"""Rebuild the motor/air comparisons from a local NF34C or NF34P package.

This command writes derived tables and the calculator in the chosen package.
No motor interface or firmware access. Run on a working copy to retain hashes.
"""

import argparse
import json
from math import isclose
from pathlib import Path

import corners
import electrical
import envelope
import ranking
import robust
import runup
import selection
import tolerance

PARTS = {"C140": "NF34C", "M150": "NF34P"}
FAMILIES = ("C140", *selection.FAMILIES)
STAGES = ("drive", "support", "variations", "ranking", "robust")


def check_candidate(spec, meta):
    """Do not silently use the unringed CFD grid for the ringed print."""
    d = meta["dimensions_mm"]
    expected = {
        "n": d["n"],
        "R": d["radius"] - d["inset"],
        "inset": d["inset"],
        "root": d["leading"],
        "lean": d["lean"],
        "t": d["blade"],
        "assembly_gap": d["gap"],
        "disc_thickness": d["disc"],
        "vane_fillet": d["foot"],
        "shroud": 0,
    }
    for k, v in expected.items():
        if not isclose(spec[k], v, abs_tol=2e-6):
            raise ValueError(f"CFD parameter does not match print: {k}")
    height = d["roof"] - d["gap"]
    corner = d["rim_corner"]
    for k, v in [
        ("corner_round", corner),
        ("rim_depth", height if corner else 0),
        ("tip_extension", 0),
    ]:
        if not isclose(spec.get(k, 0), v, abs_tol=2e-6):
            raise ValueError(f"CFD parameter does not match print: {k}")
    if not (
        spec["nominal_key"] == meta["design"]
        and spec["shoulder"] == d["shoulder"]
        and isclose(spec["roof"] - spec["gap"], height, abs_tol=2e-6)
        and isclose(spec["hub_top"] - spec["gap"], d["top"] - d["gap"], abs_tol=2e-6)
        and spec.get("rim_solid", True)
        and not spec.get("annulus")
        and not spec.get("pocket_bow")
    ):
        raise ValueError("Check the unperturbed CFD configuration")


def maps(package, candidate, meta):
    a = package / "Analysis"
    specs = json.loads((a / "cases.json").read_text())["flow"]
    mrf = selection.read(a / "transient.csv")
    moving = ranking.moving_table(a)
    for n in selection.SPEEDS:
        for suffix in "ZRH":
            key = f"N{candidate}{suffix}{n}"
            check_candidate(specs[key], meta)
            if int(specs[key]["rpm"]) != n * 1000:
                raise ValueError(f"Unexpected speed {key}")
    ref = None
    if candidate == "C140":
        ref = a / "Comparison" / "NF34P"
        selection.make_map(mrf, ref / "fan_map.csv", "M150")
        ranking.save_motion_map(ref, moving, selection.SPEEDS, "M150")
    selection.make_map(mrf, a / "fan_map.csv", candidate)
    ranking.save_motion_map(a, moving, selection.SPEEDS, candidate)
    electrical.calculator(
        a / "fan_map.csv",
        package / (PARTS[candidate] + "-Motor.html"),
        a / "Moving" / "fan_map.csv",
        PARTS[candidate],
        ref,
        inertia=meta["polar_kg_m2"],
    )


def study(package, stages=(), methods=("moving", "mrf"), codes=FAMILIES):
    a = package / "Analysis"
    meta = json.loads((package / "Checks" / "print.json").read_text())
    code, inertia = meta["design"], meta["polar_kg_m2"]
    if (
        meta["part"] != PARTS[code] + "-097"
        or meta["nominal_bore_mm"] != 0.97
        or inertia <= 0
    ):
        raise ValueError("Check the print metadata")
    maps(package, code, meta)
    for method in methods:
        moving = method == "moving"
        w = a / "Moving" if moving else a
        e = w / "Electrical"
        for task in stages:
            print(code, method, task, flush=True)
            if task == "drive":
                electrical.compare(w / "fan_map.csv", e, inertia)
                tolerance.envelope(w / "fan_map.csv", e)
                runup.tradeoff(w, inertia, 180)
            elif task == "support":
                envelope.study(w)
            elif task == "variations":
                corners.study(w)
            elif task == "ranking":
                if not moving:
                    selection.compare(
                        selection.read(a / "transient.csv"),
                        selection.read(a / "Structure/finite_rotation.csv"),
                        a,
                        codes,
                    )
                ranking.compare(a, codes=codes, moving=moving, primary=code)
            elif task == "robust":
                robust.study(a, codes=codes, moving=moving)
            else:
                raise ValueError(task)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("package", type=Path)
    ap.add_argument("--stages", choices=STAGES, nargs="+", default=())
    ap.add_argument(
        "--methods", choices=["moving", "mrf"], nargs="+", default=("moving", "mrf")
    )
    ap.add_argument("--codes", nargs="+", default=FAMILIES)
    if not __debug__:
        raise RuntimeError("Enable assertions")
    study(**vars(ap.parse_args()))
