"""Build one NF34 prototype, including the final 0.97 mm bore in every rotor file.

There is one print file. Use a new destination. Supply a previously verified
six-body mounted STEP as a reference to build the independent fit study.
"""

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
import trimesh
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

import gauge
import mounted
from print_check import verify
from rotor import Dimensions, build, export

KEY = "C140"
NAME = "NF34C"
BORE = 0.97
STEM = NAME + "-097"
RHO = 1190.0
OPEN_TIP = Dimensions(
    n=14,
    radius=16.55,
    leading=4.85,
    lean=14.0,
    gap=0.30,
    roof=1.05,
    disc=0.65,
    blade=0.65,
    hub=2.10,
    top=6.20,
    foot=0.60,
    inset=0.65,
    knee=0.47,
    nose=0.60,
    bevel=0.11,
    shoulder=(3.50, 3.00, 9.60, 12.80),
)


DESIGN = replace(OPEN_TIP, rim_corner=0.72)
PRESSURE = replace(
    OPEN_TIP,
    leading=5.25,
    lean=22,
    roof=1.12,
    disc=0.66,
    foot=0.67,
    inset=0.72,
    knee=0.60,
    nose=0.75,
    bevel=0.10,
    band_thickness=0.30,
    band_fillet=0.24,
    shoulder=(3.65, 3.05, 10.50, 14.00),
)
MODELS = {
    NAME: (KEY, DESIGN),
    "NF34P": ("M150", OPEN_TIP),
    "NF34W011": ("W011", PRESSURE),
}


def verified_model(package):
    """Reject an assembly with stale CAD metadata before preparing a preview."""
    record = json.loads((package / "Checks/print.json").read_text())
    stem = record["part"]
    name = stem.removesuffix("-097")
    key, design = MODELS[name]
    assert stem == name + "-097" and record["design"] == key
    assert record["nominal_bore_mm"] == BORE
    assert json.loads(json.dumps(asdict(design))) == record["dimensions_mm"]
    return name, key, design


def make(folder, reference=None, *, design=DESIGN, key=KEY, name=NAME):
    folder.mkdir(parents=True)
    cad = folder / "CAD"
    cad.mkdir()
    qa = folder / "Checks"
    qa.mkdir()
    prints = folder / "Print"
    prints.mkdir()
    stem = name + "-097"
    base = cad / stem
    d = design
    rotor = build(d, BORE)
    export(rotor, base, d, BORE)
    file = prints / (stem + ".stl")
    base.with_suffix(".stl").rename(file)
    mesh = trimesh.load_mesh(file)
    record = verify(file, d, BORE)
    assert abs(record["bore_inscribed_diameter_mm"] - BORE) < 0.00005
    # Compare CAD and manufacturing mesh using independent integration.
    # Some trimmed blends (notably the old D0T68 control) give inconsistent
    # adaptive quadrature even with a very small reported integration error.
    # Keep the same mesh and symmetry tolerances for the alternate rule.
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(rotor.wrapped, props, 1.0e-11)
    if (
        abs(mesh.volume / props.Mass() - 1) >= 0.0008
        or abs(mesh.moment_inertia[2, 2] / props.MatrixOfInertia().Value(3, 3) - 1)
        >= 0.001
        or np.linalg.norm(np.array(props.CentreOfMass().Coord())[:2]) >= 0.0001
    ):
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(rotor.wrapped, props)
        record["integration_method"] = "nonadaptive CAD, verified against STL"
        print("Checking fixed CAD quadrature against STL for", key)
    assert abs(mesh.volume / props.Mass() - 1) < 0.0008
    inertia = props.MatrixOfInertia().Value(3, 3) * RHO * 1.0e-15
    assert abs(mesh.moment_inertia[2, 2] * RHO * 1.0e-15 / inertia - 1) < 0.001
    assert np.linalg.norm(np.array(props.CentreOfMass().Coord())[:2]) < 0.0001
    record.update(
        design=key,
        nominal_bore_mm=BORE,
        dimensions_mm=asdict(d),
        density_kg_m3=RHO,
        integrated_volume_mm3=props.Mass(),
        mass_g=props.Mass() * RHO * 1.0e-6,
        center_mm=props.CentreOfMass().Coord(),
        geometric_eccentricity_um=1.0e3 * np.linalg.norm(mesh.center_mass[:2]),
        polar_kg_m2=inertia,
    )
    (qa / "print.json").write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    print(json.dumps(record, indent=2, allow_nan=False))
    if reference:
        assembly = cad / (name + "-Mounted.step")
        check = mounted.assemble(reference, base.with_suffix(".step"), assembly, BORE)
        (qa / "mounted.json").write_text(
            json.dumps(check, indent=2, allow_nan=False) + "\n"
        )
        gauge.generate(folder / "Fixture", assembly)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions to validate the geometry.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument("--reference", type=Path)
    ap.add_argument("--design", choices=MODELS, default=NAME)
    args = ap.parse_args()
    key, design = MODELS[args.design]
    make(args.out, args.reference, design=design, key=key, name=args.design)
    verified_model(args.out)
