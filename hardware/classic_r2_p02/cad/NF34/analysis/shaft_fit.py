"""Compare retention demand and bore opening at matched suction on the candidate wheels.

One 54 krpm pressure distribution per geometry is scaled by total axial load.
Small elastic deformation and a rigid shaft are assumed. Real diametral fit is
unknown. A required traction ratio is neither a torque rating nor a press fit
specification. Surface deformation, material damage and creep are excluded.
"""

import argparse
import hashlib
import json
from math import isclose
from pathlib import Path

import numpy as np
from bore_contact import Condensed, mechanical_demand
from contact_gap import data
from electrical import AREA, LIMIT, REFERENCE_PA, save
from ranking import make_curve, moving_table, samples
from spin import Wheel

FITS_UM = (0, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 20, 30)
FIELDS = ("displacement", "normal", "theta", "axial")


def signature(code, geometry, load):
    """Bind each reduction to the vane dimensions and source pressure histogram."""
    root = geometry["root"]
    height = round(geometry["roof"] - geometry["gap"], 6)
    if not (
        code.isalnum()
        and load.name == f"N{code}R54.csv"
        and 1 < root < 17
        and 0 < height < 6
        and geometry["n"] > 1
    ):
        raise ValueError("Check rotor and traction geometry")
    info = {
        "code": code,
        "source": "AN" + code + "R54h102",
        "geometry": geometry,
        "pressure_sha256": hashlib.sha256(load.read_bytes()).hexdigest(),
        "height_mm": height,
        "leading_mm": root,
        "bore_mm": 0.97,
        "engagement_mm": 2.42,
    }
    return info


def generate(code, geometry, load, field, dest):
    info = signature(code, geometry, load)
    if field.stem != info["source"]:
        raise ValueError("Wrong mesh for " + code)
    model = Wheel(field, load)
    if not (model.count == geometry["n"] and model.rpm == 54000):
        raise ValueError("Wrong blade count or speed")
    reduced = Condensed(model, info["leading_mm"], info["height_mm"])
    store(dest, info, reduced)
    return recover(dest, info)


def store(dest, info, model):
    dest.parent.mkdir(exist_ok=True, parents=True)
    values = {k: getattr(model, k) for k in ("nodes", "count", "radius", *FIELDS)}
    with dest.open("wb") as f:
        np.savez_compressed(
            f, parameters=json.dumps(info, sort_keys=True, allow_nan=False), **values
        )


def recover(dest, info):
    out = Condensed.__new__(Condensed)
    with np.load(dest, allow_pickle=False) as src:
        if json.loads(str(src["parameters"])) != info:
            raise ValueError("Stale bore data in " + dest.name)
        for k in FIELDS:
            setattr(out, k, src[k])
        out.nodes = int(src["nodes"])
        out.count = int(src["count"])
        out.radius = float(src["radius"])
    n = len(out.displacement)
    if not (
        n > 1
        and out.nodes >= n
        and out.count == info["geometry"]["n"]
        and isclose(out.radius, info["bore_mm"] / 2000, abs_tol=5e-8)
        and out.displacement.shape == (n, 3)
        and all(getattr(out, k).shape == (n, n) for k in FIELDS[1:])
        and all(np.isfinite(getattr(out, k)).all() for k in FIELDS)
        and np.allclose(out.normal, out.normal.T, rtol=1e-10, atol=1e-12)
        and np.all(np.diag(out.normal) > 0)
    ):
        raise ValueError("Invalid response arrays")
    return out


def points(curve, nominal, bounds):
    """Aero torque only at the interface. Bearing drag is external to the rotor."""
    yield "rest", curve(0)
    yield "R54", nominal
    for label, pa in (("400gf", REFERENCE_PA), ("3kPa", 3000)):
        if curve.knots[0].pa <= pa <= curve.knots[-1].pa:
            yield label, curve(curve.speed_at(pa))
    for mode in ("br07_10_both", "electrical"):
        r = bounds[mode]
        if not r["pa"]:
            continue
        pt = curve(float(r["rpm"]))
        if not all(
            isclose(getattr(pt, k), float(r[v]), abs_tol=1e-7)
            for k, v in (("thrust", "thrust_N"), ("pa", "pa"), ("torque", "aero_mNm"))
        ):
            raise ValueError("Load map changed since the drive comparison")
        yield mode, pt


def results(code, model, label, pt, fits=FITS_UM):
    for fit in fits:
        demand = mechanical_demand(pt.thrust, pt.torque)
        q = model.estimate(pt.rpm, pt.thrust, pt.torque, fit)
        include = q["minimum_friction_ratio"]
        if include is not None:
            need = mechanical_demand(pt.thrust, pt.torque, 2000 * model.radius)
            if not isclose(
                float(include) * q["normal_N"], need["surface_force_N"], abs_tol=1e-8
            ):
                raise ArithmeticError("Mismatched contact force and torque")
        yield {
            "geometry": code,
            "condition": label,
            "pa": pt.pa,
            "flow_L_min": pt.q,
            **demand,
            **q,
        }


def compare(root, codes, field_dir=None):
    if (
        not codes
        or len(set(codes)) != len(codes)
        or not all(k.isalnum() for k in codes)
    ):
        raise ValueError("Provide unique rotor codes")
    folder = root / "Moving/Families"
    support = root / "Structure"
    bounds = data(folder / "loaded_drive.csv")
    study = json.loads((root / "cases.json").read_text())["structure"]
    table = moving_table(root)
    output = []
    for code in codes:
        src = study["AN" + code + "R54h102"]
        if not (
            src["load"] == "N" + code + "R54.csv"
            and src["rpm"] == 54000
            and isclose(float(src["h"]), 0.102)
        ):
            raise ValueError("Mismatched loading or grid")
        load = support / "Loads" / src["load"]
        cache = support / "Bore" / (code + ".npz")
        info = signature(code, src["geometry"], load)
        if field_dir is not None:
            generate(
                code,
                src["geometry"],
                load,
                field_dir / (info["source"] + ".npz"),
                cache,
            )
        model = recover(cache, info)
        series = samples(table, code)
        curve = make_curve(series, AREA)
        nominal = next(triad[1] for triad in series if triad[1].rpm == 54000)
        limits = {
            r["screen"]: r
            for r in bounds
            if r["geometry"] == code
            and float(r["hz"]) == 100000
            and float(r["extra_mm"]) == 0
            and float(r["ceiling_A"]) == LIMIT
            and float(r["CdA_mm2"]) == AREA
        }
        for label, pt in points(curve, nominal, limits):
            output.extend(results(code, model, label, pt))
        print(code, len(output), flush=True)
    save(folder / "shaft_fit.csv", output)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("codes", nargs="+")
    ap.add_argument(
        "--field-dir",
        type=Path,
        help="Rebuild compliance matrices using finite-element input fields",
    )
    compare(**vars(ap.parse_args()))
