"""Estimate steady shaft traction with actual W011 loads and engagement.

The installed shaft is a rigid cylinder. Contact pushes only, the rotor
is linearly elastic, and traction is distributed by local normal force.
Use the same angular speed, placement and pressure-distribution stations
as placement_fit, but normalise axial pressure and drag to the flow
solver's final two-turn resultants. Never infer a recommended press fit
or combine these reactions with the separate clamped-bore stresses.
"""

import argparse
import hashlib
import json
from copy import copy
from math import isclose, isfinite
from pathlib import Path

from bore_contact import Condensed, mechanical_demand
from contact_gap import data
from electrical import save
from placement_fit import STATIONS, plan
from shaft_fit import FIELDS, recover, store
from spacer import POINTS, ROTOR
from spin import Wheel


def identity(k, h, cfg, load):
    n, gap = POINTS[k]
    g = cfg["geometry"]
    if not (
        k in STATIONS
        and h in ROTOR
        and cfg["rpm"] == n
        and cfg["h"] == h / 1000
        and cfg["load"] == load.name == f"Avg{k}.csv"
        and cfg.get("build_gap_mm", 0.30) == gap
        and g["n"] == 14
        and g["lean"] == 22
        and g["root"] == 5.25
        and isclose(g["roof"] - g["gap"], 0.82)
        and g["shroud"] == 0
    ):
        raise ValueError("Wrong mesh or pressure distribution")
    return {
        "source": f"AAvg{k}h{h}",
        "geometry": g,
        "mesh_um": h,
        "build_gap_mm": gap,
        "pressure_sha256": hashlib.sha256(load.read_bytes()).hexdigest(),
        "engagement_mm": round(2.42 + gap - 0.3, 2),
        "bore_mm": 0.97,
        "modulus_GPa": 1.0,
    }


def stiffness(model, e):
    """All four displacement responses at prescribed loads scale as 1/E."""
    if not isfinite(e) or e <= 0:
        raise ValueError("Positive elastic modulus required")
    out = copy(model)
    for name in FIELDS:
        setattr(out, name, getattr(model, name) / e)
    return out


def values(k, h, info, model, flow):
    speed, gap = POINTS[k]
    force = -float(flow["axial_N"])
    torque = float(flow["torque_mNm"])
    if not (
        flow["case"] == k
        and float(flow["rpm"]) == speed
        and int(flow["vanes"]) == 14
        and float(flow["lean_deg"]) == 22
        and isfinite(force)
        and isfinite(torque)
        and min(force, torque) > 0
    ):
        raise ValueError("Unexpected moving-grid loads")
    reach = info["engagement_mm"]
    for rpm, fit, e in plan(k):
        f, t = (force, torque) if rpm else (0, 0)
        demand = mechanical_demand(f, t, shaft_mm=1.0, depth_mm=reach)
        model_demand = mechanical_demand(
            f, t, shaft_mm=2000 * model.radius, depth_mm=reach
        )
        r = stiffness(model, e).estimate(rpm, f, t, fit)
        ratio = r["minimum_friction_ratio"]
        if ratio is not None and not isclose(
            ratio * r["normal_N"], model_demand["surface_force_N"], abs_tol=1e-8
        ):
            raise ArithmeticError("Shaft forces do not balance")
        yield dict(
            case=k,
            mesh_um=h,
            build_gap_mm=gap,
            straight_mm=reach,
            E_GPa=e,
            contact_diameter_mm=2000 * model.radius,
            contact_traction_N=model_demand["surface_force_N"],
            **demand,
            **r,
        )


def study(root, fields=None, mesh=None):
    series = data(root / "Moving/transient.csv")
    table = {r["case"]: r for r in series}
    if len(table) != len(series):
        raise ValueError("Duplicate aerodynamic result")
    index = json.loads((root / "cases.json").read_text())
    outputs = []
    for k in STATIONS:
        for h in ROTOR:
            if mesh is not None and mesh != h:
                continue
            name = f"AAvg{k}h{h}"
            cfg = index["structure"][name]
            load = root / "Structure/Loads" / cfg["load"]
            info = identity(k, h, cfg, load)
            cache = root / "Structure/Bore/Placement" / (name + ".npz")
            if fields is not None:
                wheel = Wheel(
                    fields / (name + ".npz"), load, build_gap_mm=info["build_gap_mm"]
                )
                if wheel.count != 14 or wheel.rpm != cfg["rpm"]:
                    raise ValueError("Unexpected rotor field")
                reduced = Condensed(wheel, 5.25, 0.82)
                store(cache, info, reduced)
                del wheel
            model = recover(cache, info)
            outputs.extend(values(k, h, info, model, table[k]))
            print(name, len(outputs), flush=True)
    if mesh is not None:
        return
    directory = root / "Moving/Placement"
    fitted = data(directory / "fit_detail.csv")

    def key(r, fit):
        return (
            r["case"],
            int(r["mesh_um"]),
            float(r["rpm"]),
            float(r[fit]),
            float(r["E_GPa"]),
        )

    fit_keys = {key(r, "interference_um") for r in fitted}
    grip_keys = {key(r, "diametral_interference_um") for r in outputs}
    if not (len(fitted) == len(outputs) == len(fit_keys) and grip_keys == fit_keys):
        raise ValueError("The two shaft models use different stations")
    save(directory / "grip.csv", outputs)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--fields", type=Path, help="Rebuild reductions using AAvg...npz")
    ap.add_argument(
        "--mesh",
        choices=ROTOR,
        type=int,
        help="Rebuild this mesh only without exporting the table",
    )
    study(**vars(ap.parse_args()))
