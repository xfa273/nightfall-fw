"""Rebuild the motor/air comparisons from a local NF34C or NF34P package.

This command writes derived tables and the calculator in the chosen package.
No motor interface or firmware access. Run on a working copy to retain hashes.
"""

import argparse
import json
import re
from math import isclose
from pathlib import Path

import corners
import electrical
import envelope
import mounted_sweep
import ranking
import robust
import runup
import selection
import tolerance
from contact_gap import data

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
    # Older controls rely on defaults in passage.py. A change of cone
    # or vane inlet must not be paired with the original fluid map.
    flow = {"inset": 0.28, "nose_depth": 0.60, "knee": 0.38, "bevel": 0.20, **spec}
    for source, target in (
        ("nose_depth", "nose"),
        ("knee", "knee"),
        ("bevel", "bevel"),
    ):
        if target in d:
            expected[source] = d[target]
    for k, v in expected.items():
        if not isclose(flow[k], v, abs_tol=2e-6):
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
        and not any(spec.get(k) for k in ("sleeve", "hood", "diffuser", "shield"))
    ):
        raise ValueError("Check the unperturbed CFD configuration")


def alternatives(a, specs, mrf, moving):
    """Pair every optional rotor map with its own inertia. Fail on stale data."""
    extra = {}
    for path in sorted((a / "Comparison/Rotors").glob("*.json")):
        k = path.stem
        meta = json.loads(path.read_text())
        if not (
            k == meta["design"]
            and meta["polar_kg_m2"] > 0
            and meta["nominal_bore_mm"] == 0.97
            and (re.fullmatch(r"[CU][1-9][0-9]{2}", k) or k in selection.FAMILIES)
            and isclose(
                meta["diameter_mm"], 2 * meta["dimensions_mm"]["radius"], abs_tol=1.0e-4
            )
            and meta["vane_count"] == meta["dimensions_mm"]["n"]
        ):
            raise ValueError("Inconsistent rotor record " + k)
        if k == "C140":
            continue
        speeds = ranking.available(mrf, k)
        if speeds != ranking.available(moving, k):
            raise ValueError(k + " speed mismatch")
        for n in speeds:
            for q in "ZRH":
                check_candidate(specs[f"N{k}{q}{n}"], meta)

        def group(table, k=k, speeds=speeds):
            return [
                [[p.rpm, p.q, p.pa, p.torque, p.thrust] for p in g]
                for g in ranking.samples(table, k, speeds)
            ]

        d = meta["dimensions_mm"]
        extra[k] = {
            "od": meta["diameter_mm"],
            "height": round(d["roof"] - d["gap"], 6),
            "sweep": d["lean"],
            "ring": d["rim_corner"] > 0,
            "blades": meta["vane_count"],
            "inertia": meta["polar_kg_m2"],
            "maps": {"mrf": group(mrf), "moving": group(moving)},
        }
    return extra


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
    extra = alternatives(a, specs, mrf, moving) if candidate == "C140" else {}
    mesh = a / "Moving/Families/mounted_nodes.csv"
    housing = (
        mounted_sweep.calculator_nodes(data(mesh), [candidate, *extra])
        if candidate == "C140" and mesh.is_file()
        else {}
    )
    fine = mesh.with_name("mounted_fine_nodes.csv")
    fine_housing = (
        mounted_sweep.calculator_nodes(data(fine), [candidate, *extra], mesh_um=75)
        if candidate == "C140" and fine.is_file()
        else {}
    )
    electrical.calculator(
        a / "fan_map.csv",
        package / (PARTS[candidate] + "-Motor.html"),
        a / "Moving" / "fan_map.csv",
        PARTS[candidate],
        ref,
        inertia=meta["polar_kg_m2"],
        variants=extra,
        mechanics=housing,
        fine_mechanics=fine_housing,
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
