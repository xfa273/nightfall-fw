"""Verify inertia used in acceleration calculations against STEP and print mesh.

Import the STEP again. Integrate with an independent Gauss-Kronrod rule,
splitting at spline spans. The STL uses the signed tetrahedron integral.
The checks use nominal homogeneous material, not a measurement of balance.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps


def measurement(path):
    record = json.loads((path / "Checks/print.json").read_text())
    part = record["part"]
    rpm_axis = 2
    file = path / "Print" / (part + ".stl")
    mesh = trimesh.load_mesh(file)
    if (
        hashlib.sha256(file.read_bytes()).hexdigest() != record["STL_sha256"]
        or not mesh.is_volume
        or len(mesh.faces) != record["triangles"]
    ):
        raise ValueError(f"Unverified print file: {part}")
    step = path / "CAD" / (part + ".step")
    shapes = cq.importers.importStep(str(step)).solids().vals()
    if len(shapes) != 1 or not shapes[0].isValid():
        raise ValueError("One valid STEP solid required")
    g = GProp_GProps()
    # OnlyClosed=False, IsUseSpan=True, CGFlag=True, IFlag=True.
    accuracy = BRepGProp.VolumePropertiesGK_s(
        shapes[0].wrapped, g, 1.0e-6, False, True, True, True
    )
    rho = record["density_kg_m3"] * 1.0e-6
    check = {
        "geometry": record["design"],
        "part": part,
        "density_kg_m3": record["density_kg_m3"],
        "stl_volume_mm3": mesh.volume,
        "step_volume_mm3": g.Mass(),
        "model_volume_mm3": record["integrated_volume_mm3"],
        "stl_J_gmm2": mesh.moment_inertia[rpm_axis, rpm_axis] * rho,
        "step_J_gmm2": g.MatrixOfInertia().Value(3, 3) * rho,
        "model_J_gmm2": record["polar_kg_m2"] * 1.0e9,
        "stl_eccentricity_um": np.linalg.norm(mesh.center_mass[:2]) * 1e3,
        "step_eccentricity_um": np.linalg.norm(g.CentreOfMass().Coord()[:2]) * 1e3,
        "GK_error_estimate": accuracy,
        "STEP_sha256": hashlib.sha256(step.read_bytes()).hexdigest(),
        "STL_sha256": record["STL_sha256"],
    }
    for field in ("volume_mm3", "J_gmm2"):
        for name in ("model", "stl"):
            key = f"{name}_vs_step_{field}_pct"
            check[key] = 100 * (check[name + "_" + field] / check["step_" + field] - 1)
    if not (
        0 <= accuracy < 1.0e-4
        and 0 < rho < 0.01
        and check["step_eccentricity_um"] < 0.1
        and all(abs(v) < 0.10 for k, v in check.items() if k.endswith("_pct"))
    ):
        raise ValueError(f"Check independent integrals for {part}: {check}")
    return check


def report(dest, folders):
    rows = []
    for folder in folders:
        rec = measurement(folder)
        if rec["geometry"] in [r["geometry"] for r in rows]:
            raise ValueError("Repeated shape")
        rows.append(rec)
        print(
            rec["geometry"],
            round(rec["step_J_gmm2"], 6),
            round(rec["model_vs_step_J_gmm2_pct"], 6),
            flush=True,
        )
    with dest.open("w", newline="") as output:
        out = csv.DictWriter(output, list(rows[0]))
        out.writeheader()
        out.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dest", type=Path)
    ap.add_argument("folders", nargs="+", type=Path)
    report(**vars(ap.parse_args()))
