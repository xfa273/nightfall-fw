"""Combine a deformed cyclic sector with small-displacement Y-mount solutions.

The dynamic clearance includes the azimuth of worst tilt, not manufacturing
and bearing errors. The assumed mounting face moves with the shaft. The
upper gap applies first to the original reference plane, then to the local
co-moving motor pad. No higher vibration mode or contact model is included.
"""

import argparse
import csv
import json
from math import pi
from pathlib import Path

import numpy as np
from coupling import deformed
from electrical import save


def sweep(field, geometry, supports, loads, gaps=(0.22, 0.30, 0.40)):
    """Cartesian product of tilt, axial load, build gap and rotating field."""
    with np.load(field) as data:
        assert int(data["sector_copies"]) == geometry["n"]
        z = data["xyz_mm"][2] + data["displacement_mm"][2]
        fan_height = z.max()
        assert abs(fan_height - 5.9) < 0.005
    out = []
    for tag, mount in supports.items():
        for name, load in loads.items():
            for gap in gaps:
                _, metrics = deformed(
                    field, geometry, mount, load, gap=gap, clearance_only=True
                )
                # Same drop and tilt for rotor and pad, with a differential
                # allowance for nonplanarity of the clamped patch.
                pad_gap = 6.6 - gap - fan_height - load * mount["pad_deviation_mm_N"]
                # Positive means that the rotor and frame remain separated
                # for ideal parts with a thrust bearing of zero axial play.
                out.append(
                    dict(
                        field=field.stem,
                        support=tag,
                        front_bond=mount["front_bond"],
                        load_case=name,
                        build_gap_mm=gap,
                        **metrics,
                        top_to_pad_mm=pad_gap,
                        contact_predicted=min(
                            metrics["floor_mm"], pad_gap, metrics["side_mm"]
                        )
                        <= 0,
                        axial_allowance_mm=min(metrics["floor_mm"], pad_gap),
                    )
                )
    return out


def imbalance(mass_g, rpm, eccentric_um):
    return mass_g * 1e-3 * eccentric_um * 1e-6 * (rpm * pi / 30.0) ** 2


def hub_estimate(diff_um, modulus_GPa=1.0, nu=0.35):
    """Plane-stress, free outer cylinder, smooth shaft, linear small-strain."""
    a, b = 0.485, 2.10
    hoop = diff_um / (2 * a * 1000)
    elastic_MPa = (
        modulus_GPa * 1e3 * hoop / (1 + nu * (b * b - a * a) / (b * b + a * a))
    )
    return {
        "diametral_interference_um": diff_um,
        "hoop_strain_pct": 100 * hoop,
        "modulus_GPa": modulus_GPa,
        "nu": nu,
        "elastic_hoop_MPa": elastic_MPa,
    }


def inputs(analysis):
    """Link force averages to the rotor fields and the shared support data.

    Avg-prefixed fields use pressure from a sampled extra turn at the same
    operating condition. Keep the two-turn axial mean for the mount.
    """
    moving = analysis.name == "Moving"
    root = analysis.parent if moving else analysis
    prefix = "Avg" if moving else ""
    key = json.loads((root / "cases.json").read_text())
    with (analysis / "transient.csv").open(encoding="utf-8-sig") as stream:
        flow = {prefix + r["case"]: r for r in csv.DictReader(stream)}
    return root, key, flow


def assemble(analysis, fields, mass_g):
    folder = analysis / "Structure"
    root, key, flow = inputs(analysis)
    supports = {
        p.stem: json.loads(p.read_text())
        for p in sorted((root / "Structure/Support").glob("br*.json"))
    }
    rows = []
    pulls = []
    assert supports
    for path in fields:
        field = key["spin"][path.stem]
        model = key["structure"][field["source"]]
        aero = Path(model["load"]).stem
        assert field["interference_diametral_um"] == 0
        row = flow[aero]
        assert int(row["rpm"]) == field["rpm"]
        load = -float(row["axial_N"])
        rows.extend(sweep(path, model["geometry"], supports, {aero: load}))
        for offset in (1, 5, 10, 20, 50):
            pulls.append(
                {
                    "load_case": aero,
                    "rpm": field["rpm"],
                    "mass_g": mass_g,
                    "eccentric_um": offset,
                    "radial_N": imbalance(mass_g, field["rpm"], offset),
                    "axial_N": load,
                }
            )
    save(folder / "clearances.csv", rows)
    save(folder / "eccentricity.csv", pulls)
    save(
        folder / "smooth_hub.csv",
        [
            hub_estimate(i, E)
            for E in (0.7, 1.0, 1.3)
            for i in (0, 5, 10, 15, 20, 25, 30)
        ],
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("fields", type=Path, nargs="+")
    args = ap.parse_args()
    root = args.analysis.parent if args.analysis.name == "Moving" else args.analysis
    mass = json.loads((root.parent / "Checks/print.json").read_text())["mass_g"]
    assemble(args.analysis, args.fields, mass)
