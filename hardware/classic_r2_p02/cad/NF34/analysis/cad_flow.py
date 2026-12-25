"""Independent tetrahedral fan passage made directly from a rotor STEP in mm.

Compare the rounded ends and two root blends with the structured MRF cases.
The shaft seals the printed bore; end chamfers in the bore are filled. The
same idealized surroundings, air properties and sector mean deflection apply.
"""

import argparse
import json
from pathlib import Path

import gmsh
import numpy as np
from scipy.spatial import cKDTree

from evaluate import result
from passage import header, setup
from reproduce import run, solve
from unsteady import prepare


def make_solid(step, c, phase):
    model = gmsh.model
    occ = model.occ
    n = c["n"]
    pitch = 2 * np.pi / n
    assert (
        c["profile"]
        and c["split"]
        and not c.get("annulus")
        and c["board_hole"]
        and c["outer"] == 23
        and c["floor"] == 1.2
        and np.isclose(c["hub_top"], c["gap"] + 5.90)
    )
    rotor = occ.importShapes(str(step))
    assert len(rotor) == 1 and rotor[0][0] == 3
    occ.translate(rotor, 0, 0, c["gap"])
    occ.rotate(rotor, 0, 0, 0, 0, 0, 1, phase * np.pi / 180)
    nose = c["roof"] - c.get("nose_depth", 0.60)
    plug = occ.addCylinder(0, 0, nose, 0, 0, c["hub_top"] - nose, 0.85)
    rotor = occ.fuse(rotor, [(3, plug)])[0]
    assert len(rotor) == 1
    volume = occ.getMass(*rotor[0]) - np.pi * 0.45**2 * (c["hub_top"] - nose)

    def sector(coords):
        pts = [occ.addPoint(r, 0, z) for r, z in coords]
        edges = [occ.addLine(a, b) for a, b in zip(pts, pts[1:] + pts[:1], strict=True)]
        face = occ.addPlaneSurface([occ.addCurveLoop(edges)])
        item = [
            f for f in occ.revolve([(2, face)], 0, 0, 0, 0, 0, 1, pitch) if f[0] == 3
        ]
        occ.rotate(item, 0, 0, 0, 0, 0, 1, -pitch / 2)
        return item

    moving = sector([(0.45, -0.4), (7, -0.4), (7, 0), (17, 0), (17, 6.4), (0.45, 6.4)])
    mass = occ.getMass(*moving[0])
    moving = occ.cut(moving, rotor)[0]
    assert len(moving) == 1
    check = (mass - occ.getMass(*moving[0])) * n
    print("sealed rotor mm3", volume, "from cut", check)
    assert abs(check / volume - 1) < 2e-5
    bottom = sector([(0.45, -1.6), (23, -1.6), (23, -0.4), (0.45, -0.4)])
    above = sector(
        [
            (0.45, 6.4),
            (17, 6.4),
            (17, 0.6),
            (23, 0.6),
            (23, 10.6),
            (4, 10.6),
            (4, 11.4),
            (3.5, 11.4),
            (3.5, 6.6),
            (0.45, 6.6),
        ]
    )
    occ.fragment(moving, bottom + above)
    occ.synchronize()
    volumes = model.getEntities(3)
    print(
        "sector volumes",
        [
            (
                e,
                round(occ.getMass(*e), 4),
                [round(v, 4) for v in occ.getCenterOfMass(*e)],
            )
            for e in volumes
        ],
    )
    assert len(volumes) == 3
    fluid_volume = sum(occ.getMass(*e) for e in volumes)
    (middle,) = [e for e in volumes if abs(occ.getMass(*e) - mass + volume / n) < 1e-3]
    sides = [[], []]
    for _, tag in model.getEntities(2):
        if model.getType(2, tag) == "Plane":
            x, y, _z = occ.getCenterOfMass(2, tag)
            angle = np.arctan2(y, x)
            for j, sign in enumerate([-1, 1]):
                if abs(angle - sign * pitch / 2) < 2e-7:
                    sides[j].append(tag)
    left, right = [sorted(a, key=lambda t: occ.getMass(2, t)) for a in sides]
    print("sides", sides)
    assert len(left) == len(right) >= 3
    rot = np.eye(4)
    rot[:2, :2] = [[np.cos(pitch), -np.sin(pitch)], [np.sin(pitch), np.cos(pitch)]]
    for a, b in zip(left, right, strict=True):
        assert np.allclose(
            rot[:3, :3] @ occ.getCenterOfMass(2, a),
            occ.getCenterOfMass(2, b),
            atol=5e-6,
        )
    gmsh.option.setNumber("Geometry.Tolerance", 3e-6)
    model.mesh.setPeriodic(2, right, left, rot.ravel())
    return middle, fluid_volume


def generate(step, c, h, phase=0, verbosity=2):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.NumThreads", 1)
        gmsh.option.setNumber("General.Verbosity", verbosity)
        model = gmsh.model
        model.add("air")
        middle, volume = make_solid(step, c, phase)
        opt = gmsh.option.setNumber
        opt("Mesh.MeshSizeFromPoints", 0)
        opt("Mesh.MeshSizeExtendFromBoundary", 0)
        opt("Mesh.MeshSizeFromCurvature", 11)
        opt("Mesh.MeshSizeMax", 3.8 * h)
        opt("Mesh.MeshSizeMin", 0.37 * h)
        opt("Mesh.Optimize", 1)
        opt("Mesh.OptimizeThreshold", 0.55)
        opt("Mesh.Smoothing", 5)
        tag = model.mesh.field.add("MathEval")
        model.mesh.field.setString(
            tag, "F", f"{h}*(1+0.93*Max(0,z-1.35,-z, Sqrt(x*x+y*y)-17))"
        )
        model.mesh.field.setAsBackgroundMesh(tag)
        model.mesh.generate(3)
        tags, xyz, _ = model.mesh.getNodes()

        def nodes(ids):
            return np.searchsorted(used, ids)

        t, conn = model.mesh.getElementsByType(4)
        spin = np.isin(t, model.mesh.getElementsByType(4, middle[1])[0])
        used = np.unique(conn)
        order = np.argsort(tags)
        pts = xyz.reshape(-1, 3)[order[np.searchsorted(tags[order], used)]]
        tet = nodes(conn).reshape(-1, 4)
        assert spin.sum() > 0
        tri, _points = model.mesh.getElementsByType(2)
        print("points tets surface", len(pts), len(tet), len(tri))
    finally:
        gmsh.finalize()

    def jacdet(coords):
        s = coords[tet]
        return np.linalg.det(s[:, 1:, :] - s[:, 0:1, :])

    det = jacdet(pts)
    print("meshed volume", det.sum() / 6, volume, "range", det.min(), det.max())
    assert np.all(det > 0) and abs(det.sum() / 6 / volume - 1) < 0.005
    return pts, tet, spin


def warp(pts, c):
    r = np.hypot(*pts[:, :2].T)
    z = pts[:, 2]
    out = pts.copy()
    station, axial, low, high = np.array(c["deflection"]).T
    mix = np.clip((z - c["gap"]) / (c["roof"] - c["gap"]), 0, 1)
    ur = (1 - mix) * np.interp(r, station, low) + mix * np.interp(r, station, high)
    ramp = np.clip((17 - r) / (17 - c["R"] - c["inset"]), 0, 1)
    ramp *= np.clip(
        np.minimum(
            z / c["gap"],
            (c["hub_top"] - z) / (c["hub_top"] - c["roof"] - c["disc_thickness"]),
        ),
        0,
        1,
    )
    out[:, 2] += ramp * np.interp(r, station, axial)
    out[:, :2] *= (1 + ur * ramp / r)[:, None]
    return out


def write_mesh(case, pts, tet, spin, c):
    nt = len(tet)
    tri = tet[:, [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]]].reshape(-1, 3)
    # Sorting a packed integer key is much faster than sorting vertex triples.
    key = np.sort(tri, axis=1).astype("int64")
    keys = (key[:, 0] * len(pts) + key[:, 1]) * len(pts) + key[:, 2]
    order = keys.argsort(kind="stable")
    assert len(pts) ** 3 < 2**63
    pairs = np.diff(keys[order]) == 0
    assert not np.any(pairs[:-1] & pairs[1:])
    inner = order[:-1][pairs]
    other = order[1:][pairs]
    outer = order[~(np.r_[pairs, False] | np.r_[False, pairs])]
    assert len(inner) * 2 + len(outer) == 4 * nt
    a = outer
    x, y, z = pts[tri[a]].transpose(2, 0, 1)
    r = np.hypot(x, y)
    theta = np.arctan2(y, x)
    p = np.full(len(a), 2)

    def at(v, target):
        return np.all(abs(v - target) < 8e-6, axis=1)

    p[np.all((r < 16.85) & (z > 0.05) & (z < 6.35), axis=1)] = 1
    p[at(r, 0.45)] = 3
    p[at(r, 23) & (z.mean(axis=1) < 0)] = 4
    p[(at(r, 23) & (z.mean(axis=1) > 0)) | at(z, 11.4)] = 5
    p[at(theta, -np.pi / c["n"])] = 6
    p[at(theta, np.pi / c["n"])] = 7
    assert np.all(spin[a[p == 1] // 4])
    assert np.all(~spin[a[np.isin(p, [4, 5])] // 4])
    assert np.sum(p == 6) == np.sum(p == 7) > 0
    print("patch faces", np.bincount(p))
    assert np.bincount(p)[1:].min() > 0
    i = np.lexsort((other // 4, inner // 4))
    b = np.argsort(p, kind="stable")
    # order and orient the two cyclic patches explicitly. Each face must
    # start at the same point, followed by the opposite traversal.
    first = outer[b[p[b] == 6]]
    last = outer[b[p[b] == 7]]
    pitch = 2 * np.pi / c["n"]
    T = np.array(
        [
            [np.cos(pitch), -np.sin(pitch), 0],
            [np.sin(pitch), np.cos(pitch), 0],
            [0, 0, 1],
        ]
    )
    left = np.unique(tri[first])
    right = np.unique(tri[last])
    dd, permutation = cKDTree(pts[right]).query(pts[left] @ T.T)
    assert dd.max() < 2e-5 and len(np.unique(permutation)) == len(right) == len(left)
    links = np.full(len(pts), -1, dtype=int)
    links[left] = right[permutation]
    pts[links[left]] = pts[left] @ T.T
    target = links[tri[first]][:, [0, 2, 1]]

    def key3(nodes):
        k = np.sort(nodes, axis=1)
        return (k[:, 0] * len(pts) + k[:, 1]) * len(pts) + k[:, 2]

    idx1 = key3(target)
    idx2 = key3(tri[last])
    assert np.array_equal(np.sort(idx1), np.sort(idx2))
    reorder = idx2.argsort()[idx1.argsort().argsort()]
    endfaces = last[reorder]
    assert np.all(
        np.any(
            np.all(
                np.stack([np.roll(tri[endfaces], j, axis=1) for j in range(3)])
                == target,
                axis=2,
            ),
            axis=0,
        )
    )
    tri[endfaces] = target
    b[p[b] == 7] = b[p[b] == 7][reorder]
    faces = np.r_[inner[i], outer[b]]
    neighbour = other[i] // 4
    assert np.all(faces[: len(other)] // 4 < neighbour)
    coords = warp(pts, c)
    check = coords[tet]
    det = np.linalg.det(check[:, 1:, :] - check[:, 0:1, :])
    assert np.all(det > 0)
    d = case / "constant/polyMesh"
    d.mkdir(parents=True)

    def put(name, kind, data, fmt):
        with (d / name).open("w") as f:
            f.write(header(name, kind) + str(len(data)) + "\n(\n")
            np.savetxt(f, data, fmt=fmt)
            f.write(")\n")

    put("points", "vectorField", coords * 0.001, "(%.12g %.12g %.12g)")
    put("faces", "faceList", tri[faces], "3(%d %d %d)")
    put("owner", "labelList", faces // 4, "%i")
    put("neighbour", "labelList", neighbour, "%i")
    patches = ["rotor", "stationary", "core", "inlet", "outlet", "sideA", "sideB"]
    with (d / "boundary").open("w") as f:
        f.write(header("boundary", "polyBoundaryMesh") + str(len(patches)) + "\n(\n")
        start = len(inner)
        for k, tag in enumerate(patches, 1):
            kind = ["wall", "wall", "patch", "patch", "patch", "cyclic", "cyclic"][
                k - 1
            ]
            count = np.sum(p == k)
            f.write(f"{tag}\n{{\ntype {kind};\nnFaces {count};\nstartFace {start};\n")
            if kind == "cyclic":
                f.write(
                    f"neighbourPatch {patches[12 - k]};\ntransform rotational;\nrotationAxis (0 0 1);\nrotationCentre (0 0 0);\n"
                )
            f.write("}\n")
            start += count
        f.write(")\n")
    with (d / "cellZones").open("w") as f:
        f.write(
            header("cellZones", "regIOobject")
            + "1\n(\nspinning\n{\ntype cellZone;\ncellLabels List<label>\n"
        )
        f.write(str(spin.sum()) + "\n(\n")
        np.savetxt(f, np.flatnonzero(spin), fmt="%d")
        f.write(");\n}\n)\n")
    np.savez_compressed(
        case / "grid.npz",
        ids=np.arange(nt),
        vertices_mm=coords,
        tetrahedra=tet,
        rotating=spin,
    )


def improve(case, convection=None):
    f = case / "system/fvSolution"
    text = f.read_text()
    assert "nNonOrthogonalCorrectors 0;" in text
    f.write_text(
        text.replace("nNonOrthogonalCorrectors 0;", "nNonOrthogonalCorrectors 1;")
    )

    if convection is not None:
        if convection not in ("upwind", "linearUpwindV grad(U)", "limitedLinearV 1"):
            raise ValueError(convection)
        # Use bounded gradients on the unstructured mesh. Cell limiting
        # controls overshoots at the radial interface/fillet transitions.
        f = case / "system/fvSchemes"
        text = f.read_text().replace(
            "gradSchemes { default Gauss linear; }",
            "gradSchemes { default Gauss linear; grad(U) cellLimited Gauss linear 1; grad(p) cellLimited Gauss linear 0.8; }",
        )
        assert "Gauss limitedLinearV 1;" in text
        f.write_text(
            text.replace(
                "Gauss limitedLinearV 1;", "Gauss " + convection + ";"
            ).replace("limited 0.65;", "limited 0.5;")
        )


def build(step, c, case):
    c = dict(c, case=case.name)
    case.mkdir(parents=True)
    (case / "conditions.json").write_text(json.dumps(c, indent=2))
    write_mesh(case, *generate(step, c, c["tet_mm"], c["phase_deg"]), c)
    setup(**dict(c, case=case))
    improve(case)
    run(case, "checkMesh", "meshlog")


def launch(step, c, out, prepare_only=False):
    if not __debug__:
        raise RuntimeError("Enable assertions for mesh validation")
    spr, revs, ranks = c["spr"], c["revs"], c.get("mpi_ranks", 1)
    assert spr % 5 == 0 and revs >= 2
    pre = out.parent / ("pre_" + out.name)
    if not pre.exists():
        build(step, c, pre)
    assert json.loads((pre / "conditions.json").read_text()) == dict(c, case=pre.name)
    if not prepare_only:
        assert "Mesh OK" in (pre / "meshlog").read_text()
        if not out.exists():
            if not (pre / str(c["steps"])).exists():
                solve(pre, "simpleFoam", ranks)
            prepare(pre, out, 60 / c["rpm"] / spr, spr * revs)
            improve(out, c.get("convection", "linearUpwindV grad(U)"))
        solve(out, "pimpleFoam", ranks)
        print(json.dumps(result(out), indent=2))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("step", type=Path)
    ap.add_argument("source", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--size", type=float, default=0.20)
    ap.add_argument("--phase", type=float, default=0.0)
    ap.add_argument(
        "--convection",
        choices=["upwind", "linearUpwindV grad(U)", "limitedLinearV 1"],
        default="linearUpwindV grad(U)",
    )
    ap.add_argument("--mpi", type=int, default=1)
    ap.add_argument("--spr", type=int, default=5400)
    ap.add_argument("--revs", type=int, default=4)
    ap.add_argument("--prepare-only", action="store_true")
    a = ap.parse_args()
    c = json.loads((a.source / "conditions.json").read_text())
    for k in ("unsteady", "dt", "periods"):
        c.pop(k, None)
    c.update(
        spr=a.spr,
        revs=a.revs,
        tet_mm=a.size,
        phase_deg=a.phase,
        convection=a.convection,
        mpi_ranks=a.mpi,
        source=a.source.name,
    )
    launch(a.step, c, a.out, a.prepare_only)
