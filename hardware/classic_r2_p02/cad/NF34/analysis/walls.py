"""Separate final-instant wall torque and check it against the forces history.

Use pimpleFoam -postProcess on a copy. No solver data are changed. Positive
torque means shaft input. Incoming/return flow estimates are not part of the
pressure or motor calculation.
"""

import argparse
import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from aeroload import values
from pack_flow import write

RHO = 1.20


def patch(path, name, faces=None):
    t = path.read_text().split("\n    " + name + "\n", 1)[1].split("\n    }", 1)[0]
    # OpenFOAM collapses constant patches, including a shut-off inlet.
    match = re.search(r"\bvalue\s+uniform\s+([^;]+);", t)
    if match:
        if faces is None or faces < 1:
            raise ValueError("Face count required for a uniform patch")
        value = match.group(1).strip()
        components = [float(q) for q in value.strip("()").split()]
        if len(components) not in (1, 3) or not np.isfinite(components).all():
            raise ValueError("Expected a finite scalar or vector")
        return np.tile(components, faces)
    vals = t.split("\n(\n", 1)[1].split("\n)", 1)[0]
    return np.fromstring(vals.replace("(", "").replace(")", ""), sep=" ")


def side(poly, name):
    block = (
        (poly / "boundary")
        .read_text()
        .split("\n" + name + "\n{", 1)[1]
        .split("}", 1)[0]
    )
    count = int(re.search(r"nFaces\s+(\d+);", block)[1])
    j = int(re.search(r"startFace\s+(\d+);", block)[1])
    with (poly / "faces").open() as fp:
        for line in fp:
            if line.strip() == "(":
                break
        for _ in range(j):
            next(fp)
        faces = np.array([next(fp).strip()[2:-1].split() for _ in range(count)], int)
    assert faces.shape == (count, 4)
    verts = values(poly / "points").reshape(-1, 3)[faces]
    owner = values(poly / "owner", int)[j : j + count]
    a, b, c, d = verts.transpose(1, 0, 2)
    area = 0.5 * np.cross(c - a, d - b)
    middle = verts.mean(axis=1)
    # OpenFOAM face centroid from the four triangles about their vertex mean.
    areas = np.linalg.norm(
        np.cross(verts - middle[:, None], np.roll(verts, -1, axis=1) - middle[:, None]),
        axis=2,
    )
    centers = (middle[:, None] + verts + np.roll(verts, -1, axis=1)) / 3
    center = np.sum(centers * areas[:, :, None], axis=1) / areas.sum(axis=1)[:, None]
    return owner, center, area


def post(d, dest):
    for name in ("system", "constant"):
        shutil.copytree(d / name, dest / name)
    t = max((p for p in d.glob("0.*") if p.is_dir()), key=lambda p: float(p.name))
    shutil.copytree(t, dest / t.name)
    with (dest / "post.log").open("w") as fp:
        subprocess.run(
            [
                "pimpleFoam",
                "-case",
                str(dest),
                "-postProcess",
                "-latestTime",
                "-funcs",
                "(yPlus wallShearStress)",
            ],
            stdout=fp,
            stderr=subprocess.STDOUT,
            check=True,
        )
    return dest / t.name


def wall(d, last):
    spec = json.loads((d / "conditions.json").read_text())
    assert spec["profile"] and not spec["shroud"] and not spec["laminar"]
    repeat = 1 if spec.get("annulus") else spec["n"]
    with np.load(d / "grid.npz") as g:
        cells = np.argwhere(g["ids"] >= 0)
        r, z = g["r"], g["z"]
    owners, centers, area = side(d / "constant/polyMesh", "rotor")
    yp = patch(last / "yPlus", "rotor", len(owners))
    pressure = RHO * values(last / "p")[owners]
    shear = -RHO * patch(last / "wallShearStress", "rotor", len(owners)).reshape(-1, 3)
    assert len(shear) == len(owners) == len(yp)
    fa = area * pressure[:, None]
    size = np.linalg.norm(area, axis=1)
    fb = shear * size[:, None]

    def moment(force):
        return -np.cross(centers, force)[:, 2] * repeat * 1000

    a, b = moment(fa), moment(fb)
    reference = np.loadtxt(d / "postProcessing/torque/0/moment.dat")[-1]
    goal = -reference[[6, 9]] * 1000 * repeat
    assert np.isclose(float(last.name), reference[0], rtol=2e-5)
    assert np.allclose([a.sum(), b.sum()], goal, rtol=0.002, atol=5e-6), (
        a.sum(),
        b.sum(),
        goal,
    )
    # Classify wall facets by their fluid-side cell in the original mesh,
    # before bow, blade fillet and shoulder mapping. The rotating disk OD
    # has a vertical edge plus the back, underside, and blade/hub boundaries.
    ir, _, iz = cells[owners].T
    radius = (r[ir] + r[ir + 1]) / 2
    height = (z[iz] + z[iz + 1]) / 2
    top = spec["roof"] + spec["disc_thickness"]
    od = spec["R"] + spec.get("inset", 0.28)
    # Below the disk includes the fillet, underside, and hub nose. At its
    # elevation an owner outside the OD is on the cylindrical rim.
    groups = {
        "all": np.ones_like(a, dtype=bool),
        "motor_side": height > top,
        "rim": (height < top) & (height > spec["roof"]) & (radius > od),
        "inlet_side": height < spec["roof"],
    }
    assert np.all(sum(groups.values()) == 2)
    rows = []
    for k, mask in groups.items():
        p = a[mask].sum()
        q = b[mask].sum()
        rows.append(
            {
                "case": d.name,
                "region": k,
                "faces": len(a[mask]) * repeat,
                "area_mm2": 1e6 * size[mask].sum() * repeat,
                "yplus_p50": np.median(yp[mask]),
                "yplus_p95": np.percentile(yp[mask], 95),
                "yplus_max": np.max(yp[mask]),
                "pressure_mNm": p,
                "friction_mNm": q,
                "total_mNm": p + q,
                "share_pct": 100 * (p + q) / goal.sum(),
                "reconstruction_mNm": (a.sum() + b.sum() - goal.sum())
                if k == "all"
                else None,
            }
        )
    return rows


def evaluate(d):
    with tempfile.TemporaryDirectory() as scratch:
        last = post(d, Path(scratch))
        return wall(d, last)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dest", type=Path)
    ap.add_argument("cases", type=Path, nargs="+")
    args = ap.parse_args()
    rows = []
    for d in args.cases:
        rows.extend(evaluate(d))
    write(args.dest, rows)
