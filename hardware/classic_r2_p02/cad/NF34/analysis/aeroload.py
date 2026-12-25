"""Axial pressure-force distribution of a single saved OpenFOAM rotor field.

A circumferentially averaged, one-way load approximation for the NF34 rotors.
Each bin is the sum over all exposed rotor faces, including an inlet ring if present.
No time averaging or fluid/solid iteration is hidden in this conversion.
"""

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np


def values(path, kind=float):
    block = path.read_text().split("\n(\n", 1)[1].split("\n)\n", 1)[0]
    return np.fromstring(block.replace("(", "").replace(")", ""), sep=" ", dtype=kind)


def wall_force(d):
    c = json.loads((d / "conditions.json").read_text())
    if (
        not (d / "log")
        .read_text()
        .strip()
        .removesuffix("Finalising parallel run")
        .strip()
        .endswith("End")
        or "unsteady" not in c
    ):
        raise ValueError("Run to the final time first")
    repeat = 1 if c.get("annulus") else c["n"]
    last = max(
        (x for x in d.iterdir() if re.fullmatch(r"[.0-9]+", x.name)),
        key=lambda x: float(x.name),
    )
    mesh = d / "constant/polyMesh"
    patch = (mesh / "boundary").read_text().split("\nrotor\n{")[1].split("}")[0]
    start = int(re.search(r"startFace (\d+);", patch)[1])
    count = int(re.search(r"nFaces (\d+);", patch)[1])
    owner = values(mesh / "owner", int)[start : start + count]
    faces = (mesh / "faces").read_text().split("\n(\n", 1)[1].splitlines()
    f = np.array([s[2:-1].split() for s in faces[start : start + count]], int)
    assert f.shape == (count, 4)
    pts = values(mesh / "points").reshape(-1, 3)[f]
    # Mesh normals point out of the fluid. Zero-gradient p copies the owner cell.
    a, b, e, g = pts.transpose(1, 0, 2)
    area = 0.5 * np.cross(e - a, g - b)
    radius = np.linalg.norm(pts.mean(axis=1)[:, :2], axis=1) * 1000
    assert (
        "zeroGradient"
        in (last / "p").read_text().split("\n    rotor\n", 1)[1].split("}")[0]
    )
    dp = 1.2 * values(last / "p")[owner]
    load = area[:, 2] * dp * repeat
    force = np.loadtxt(d / "postProcessing/torque/0/force.dat")[-1]
    assert np.isclose(force[0], float(last.name))
    assert np.isclose(force[6] * repeat, load.sum(), atol=1e-7, rtol=1e-5)
    print(
        d.name,
        "time s",
        last.name,
        "axial pressure N",
        load.sum(),
        "viscous N",
        force[9] * repeat,
    )
    return radius, load


def reference_radii(radius, config):
    """Assign the expanded rim to the last FE annulus without losing load.

    The last bin ends at the nominal outer radius of the unstrained part.
    A conical rotating wall can carry axial pressure beyond that radius.
    Reject points outside the actual radial displacement envelope.
    """
    end = round(config["R"] + config.get("inset", 0.28), 6)
    expansion = max(
        (max(row[2:]) for row in config.get("deflection") or []), default=0.0
    )
    if not np.all((radius >= 0) & (radius <= end + max(0.0, expansion) + 2e-5)):
        raise ValueError("Face lies outside the deformed rotor")
    edges = np.r_[0, np.arange(2.75, end - 0.45, 0.50), end]
    return np.minimum(radius, end), edges


def write(d, output):
    radius, load = wall_force(d)
    # Map the hub load inside r=2.1 to the first loaded annulus.
    config = json.loads((d / "conditions.json").read_text())
    radius, edges = reference_radii(radius, config)
    force = np.histogram(radius, bins=edges, weights=load)[0]
    assert np.isclose(force.sum(), load.sum())
    with output.open("w", newline="") as fp:
        table = csv.writer(fp)
        table.writerow(("r_inner_mm", "r_outer_mm", "axial_N"))
        table.writerows(zip(edges[:-1], edges[1:], force, strict=True))


def distribute(path, mesh, top, copies):
    """Apply each annulus' axial resultant to projected top facets via lumping."""
    table = np.loadtxt(path, delimiter=",", skiprows=1)
    assert len(table) >= 2 and table.shape[1] == 3 and np.isfinite(table).all()
    assert np.allclose(table[:-1, 1], table[1:, 0]) and table[0, 0] == 0
    assert np.all(table[:, 1] > table[:, 0])
    facets = mesh.facets[:, top].T
    tri = mesh.p.T[facets]
    r = np.linalg.norm(tri.mean(axis=1)[:, :2], axis=1) * 1000
    a, b, c = tri.transpose(1, 0, 2)
    area = abs(0.5 * np.cross(c - a, b - a)[:, 2])
    assert r.max() <= table[-1, 1] + 1e-5 and abs(r.max() - table[-1, 1]) < 0.3
    index = np.searchsorted(table[:, 1], r, side="left")
    face_area = np.bincount(index, weights=area, minlength=len(table))
    assert min(face_area) > 0
    force = area * (table[:, 2] / face_area)[index] / copies
    nodes = np.bincount(
        facets.ravel(), weights=np.repeat(force / 3, 3), minlength=mesh.p.shape[1]
    )
    assert np.isclose(nodes.sum() * copies, table[:, 2].sum())
    return nodes


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for the force checks.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.run, args.output)
