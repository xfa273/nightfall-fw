"""Solve an NF34 case with actual mesh rotation and absolute velocity.

The mounted full wheel uses three AMIs. An axisymmetric stationary envelope
also permits a one-passage moving grid without AMI interpolation. In this
control, stationary surfaces keep zero absolute velocity as the nodes move
tangentially. The moving-grid runs start at zero rotor angle.

Split the exact cell zone at its interfaces, retaining cell numbers, patch
order and all external face lists.  Start from absolute velocity. Use a new
case, with no MRF terms, no restart flux and no changes to the source files.
"""

import argparse
import json
import re
import shutil
from pathlib import Path

import numpy as np
from aeroload import values
from evaluate import result
from passage import header
from reproduce import run, solve


def read_list(path, marker):
    data = path.read_text().split(marker, 1)[1].split("\n)", 1)[0]
    return np.fromstring(
        data.replace("4(", "").replace("(", "").replace(")", ""),
        sep=" ",
        dtype=np.int32,
    )


def split(case):
    poly = case / "constant/polyMesh"
    vertices = values(poly / "points").reshape(-1, 3)
    faces = read_list(poly / "faces", "\n(\n").reshape(-1, 4)
    ow = values(poly / "owner", int)
    nb = values(poly / "neighbour", int)
    assert len(ow) == len(faces) and np.all(nb > ow[: len(nb)])
    nc = 1 + max(ow.max(), nb.max())
    spin = np.zeros(nc, dtype=bool)
    ids = read_list(poly / "cellZones", "cellLabels List<label>\n")
    assert len(ids) == ids[0] + 1
    spin[ids[1:]] = True
    assert 0 < spin.sum() < nc
    moving = spin[ow]
    interface = moving[: len(nb)] != spin[nb]
    seam = np.flatnonzero(interface)
    m = vertices[faces[seam]].mean(axis=1)
    eye = np.isclose(m[:, 2], -0.0004, atol=1e-9, rtol=0.0)
    back = np.isclose(m[:, 2], 0.0064, atol=1e-9, rtol=0.0)
    edge = ~(eye | back)
    assert np.allclose(np.linalg.norm(vertices[faces[seam[edge]], :2], axis=2), 0.017)
    # Every rotating point on the interface has its own label. Retain the
    # old point numbers for stationary faces and for all interior vertices.
    seampts = np.unique(faces[seam])
    new_id = np.arange(len(vertices))
    new_id[seampts] = np.arange(len(seampts)) + len(vertices)
    points = np.vstack((vertices, vertices[seampts]))
    inside = np.flatnonzero(~interface)
    same = np.r_[inside, np.arange(len(nb), len(ow))]
    first = faces[same].copy()
    first[moving[same]] = new_id[first[moving[same]]]
    all_faces = [first]
    all_ow = [ow[same]]
    split_names = []
    start = len(same)
    patches = (poly / "boundary").read_text()
    patches = re.sub(
        r"startFace\s+(\d+);",
        lambda q: "startFace " + str(int(q[1]) - len(seam)) + ";",
        patches,
    )
    patches = patches.replace("\n5\n(\n", "\n11\n(\n")
    assert "\n11\n(\n" in patches
    patches = patches.rsplit("\n)", 1)[0] + "\n"
    for k, which in (("Eye", eye), ("Back", back), ("Edge", edge)):
        f = seam[which]
        assert len(f) > 0
        for prefix, twin, rotor in [("rot", "stat", True), ("stat", "rot", False)]:
            name = prefix + k
            split_names.append(name)
            reverse = moving[f] != rotor
            piece = faces[f].copy()
            piece[reverse] = piece[reverse, ::-1]
            all_faces.append(new_id[piece] if rotor else piece)
            all_ow.append(np.where(reverse, nb[f], ow[f]))
            patches += (
                name
                + """
{
    type cyclicAMI;
    neighbourPatch """
                + twin
                + k
                + """;
    transform noOrdering;
    matchTolerance 0.0001;
    nFaces """
                + str(len(f))
                + """;
    startFace """
                + str(start)
                + """;
}
"""
            )
            start += len(f)
    (poly / "boundary").write_text(patches + ")\n")
    ow2 = np.hstack(all_ow)
    f2 = np.vstack(all_faces)
    assert start == len(ow2) == len(f2) == len(faces) + len(seam)
    mark = np.zeros(len(points), np.int8)
    mark[f2[spin[ow2]]] = 1
    assert not mark[f2[~spin[ow2]]].any()
    assert np.all(np.bincount(f2.ravel(), minlength=len(points)) > 0)
    for obj, kind, data, fmt in [
        ("points", "vectorField", points, "(%.12g %.12g %.12g)"),
        ("faces", "faceList", f2, "4(%d %d %d %d)"),
        ("owner", "labelList", ow2, "%d"),
        ("neighbour", "labelList", nb[inside], "%d"),
    ]:
        with (poly / obj).open("w") as fp:
            fp.write(header(obj, kind) + str(len(data)) + "\n(\n")
            np.savetxt(fp, data, fmt=fmt)
            fp.write(")\n")
    return split_names


def motion(case, rpm, whole=False):
    """Move a cell zone for an annulus, or the entire cyclic passage grid."""
    (case / "constant/MRFProperties").unlink()
    (case / "constant/dynamicMeshDict").write_text(
        header("dynamicMeshDict")
        + """
dynamicFvMesh dynamicMotionSolverFvMesh;
motionSolverLibs (fvMotionSolvers);
motionSolver solidBody;
cellZone spinning;
solidBodyMotionFunction rotatingMotion;
origin (0 0 0);
axis (0 0 1);
omega """
        + str(rpm * np.pi / 30)
        + ";\n"
    )
    if not whole:
        path = case / "constant/dynamicMeshDict"
        path.write_text(path.read_text().replace("cellZone spinning;\n", ""))


def moving_wall(t):
    t, n = re.subn(
        r"(\n    rotor\s*\{\s*type\s+)fixedValue;", r"\1movingWallVelocity;", t
    )
    assert n == 1
    return t


def prepare(
    source, case, revs=4, spr=1260, ranks=8, start=None, steps=None, scheme="Euler"
):
    c = json.loads((source / "conditions.json").read_text())
    assert c["split"]
    whole = bool(c.get("annulus"))
    assert whole == bool(c.get("mount"))
    if not whole:
        # An optional stationary annular cover is also axisymmetric.
        # Its surface belongs to the zero absolute velocity patch.
        assert not c.get("gas")
        assert "cyclic;" in (source / "constant/polyMesh/boundary").read_text()
    if start is None:
        start = max(
            (p for p in source.glob("0.*") if p.is_dir()), key=lambda p: float(p.name)
        ).name
    if steps is None:
        assert np.isclose(float(start), c["dt"] * c["unsteady"], rtol=1e-5)
        steps = revs * spr
    assert steps > 0 and steps % 5 == 0 and spr % 5 == 0
    case.mkdir(parents=True)
    for path in ["constant", "system"]:
        shutil.copytree(source / path, case / path)
    shutil.copy(source / "grid.npz", case)
    motion(case, c["rpm"], whole)
    if scheme not in ("Euler", "backward"):
        raise ValueError("Use Euler or backward time integration")
    schemes = case / "system/fvSchemes"
    temporal = "ddtSchemes { default Euler; }"
    if temporal not in schemes.read_text():
        raise ValueError("Unexpected time scheme of base case")
    schemes.write_text(
        schemes.read_text().replace(temporal, temporal.replace("Euler", scheme))
    )
    additions = split(case) if whole else []
    out = case / "0"
    out.mkdir()
    fields = ["p", "U"] if c["laminar"] else ["p", "U", "k", "omega", "nut"]
    for name in fields:
        t = (source / start / name).read_text().replace('"' + start + '"', '"0"')
        if name == "U":
            t = moving_wall(t)
        pos = t.rindex("\n}")
        t = (
            t[:pos]
            + "\n"
            + "\n".join(f"    {tag} {{ type cyclicAMI; }}" for tag in additions)
            + t[pos:]
        )
        (out / name).write_text(t)
    dt = 60 / c["rpm"] / spr
    f = case / "system/controlDict"
    t = f.read_text().replace(
        f"writeInterval {c['unsteady']};", f"writeInterval {steps};"
    )
    t = re.sub(r"deltaT [^;]+;", f"deltaT {dt:.12g};", t)
    t = re.sub(r"endTime [^;]+;", f"endTime {steps * dt:.12g};", t)
    f.write_text(t)
    f = case / "system/fvSolution"
    f.write_text(
        f.read_text().replace(
            "PIMPLE\n{", "PIMPLE\n{\n    correctPhi no;\n    checkMeshCourantNo true;"
        )
    )
    c.update(
        case=case.name,
        source=source.name,
        sliding=True,
        use_ami=whole,
        time_scheme=scheme,
        source_time=start,
        spr=spr,
        revs=revs,
        dt=dt,
        periods=steps / spr,
        unsteady=steps,
        mpi_ranks=ranks,
    )
    (case / "conditions.json").write_text(json.dumps(c, indent=2))


def report(case):
    data = result(case)
    data["zone"] = "sliding"
    cfg = json.loads((case / "conditions.json").read_text())
    if not cfg.get("annulus"):
        data["zone"] = "rotating_grid"
    assert cfg.get("sliding") and not (case / "constant/MRFProperties").exists()
    log = (case / "log").read_text()
    weights = re.findall(
        r"sum\(weights\).*?min:?\s*=?\s*([0-9.+eE-]+).*?max:?\s*=?\s*([0-9.+eE-]+)", log
    )
    if weights:
        bounds = np.asarray(weights, float)
        data.update(
            min_ami_weight_sum=float(bounds[:, 0].min()),
            max_ami_weight_sum=float(bounds[:, 1].max()),
        )
    return data


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source", type=Path)
    ap.add_argument("dest", type=Path)
    ap.add_argument("--spr", type=int, default=1260)
    ap.add_argument("--revs", type=int, default=4)
    ap.add_argument("--mpi", type=int, default=8)
    ap.add_argument("--scheme", choices=["Euler", "backward"], default="Euler")
    ap.add_argument("--prepare-only", action="store_true")
    a = ap.parse_args()
    prepare(a.source, a.dest, a.revs, a.spr, a.mpi, scheme=a.scheme)
    if not a.prepare_only:
        run(a.dest, "checkMesh", "meshlog")
        solve(a.dest, "pimpleFoam", a.mpi)
        print(json.dumps(report(a.dest), indent=2))
