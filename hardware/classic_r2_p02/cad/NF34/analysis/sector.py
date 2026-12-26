"""One blade pitch with periodic displacement constraints, by default 30 degrees."""

import gmsh
import numpy as np
from scipy.sparse import coo_matrix
from skfem import MeshTet


def engaged_nodes(radius_m, z_m, bore_mm, build_gap_mm=0.30):
    """Clamp the actual shaft overlap, with the vane bottom at local z=0."""
    if not (0 < build_gap_mm < 0.70 and bore_mm > 0):
        raise ValueError("Check shaft hole and axial placement inside the pocket")
    # Seat z=7.60 minus 4.00 of protrusion, minus the build gap.
    shaft_start_m = (3.60 - build_gap_mm) * 0.001
    return np.flatnonzero(
        (radius_m <= (0.5 * bore_mm + 0.0001) * 0.001) & (z_m >= shaft_start_m - 1e-9)
    )


def sector(step, h, angle=np.pi / 6, offset_deg=0.0):
    gmsh.initialize()
    gmsh.option.setNumber("General.NumThreads", 1)
    gmsh.option.setNumber("General.Verbosity", 2)
    model = gmsh.model
    occ = model.occ
    inp = occ.importShapes(str(step))
    if offset_deg:
        # Move the cut away from accidental tangencies at the vane tips.
        occ.rotate(inp, 0, 0, 0, 0, 0, 1, np.deg2rad(offset_deg))
    occ.synchronize()
    assert len(model.getEntities(3)) == 1
    expected_volume = occ.getMass(*model.getEntities(3)[0]) * angle / (2 * np.pi)
    cyl = occ.addCylinder(0, 0, -1, 0, 0, 9, 18, angle=angle)
    occ.rotate([(3, cyl)], 0, 0, 0, 0, 0, 1, -angle / 2)
    occ.intersect(inp, [(3, cyl)])
    occ.synchronize()
    assert len(model.getEntities(3)) == 1
    assert np.isclose(
        occ.getMass(*model.getEntities(3)[0]), expected_volume, rtol=5e-5
    ), "Check the input part and blade count"
    left, right = [], []
    for _, tag in model.getEntities(2):
        if model.getType(2, tag) != "Plane":
            continue
        x, y, _z = occ.getCenterOfMass(2, tag)
        a = np.arctan2(y, x)
        if abs(a - angle / 2) < 1e-8:
            right.append(tag)
        if abs(a + angle / 2) < 1e-8:
            left.append(tag)
    print("sector", occ.getMass(*model.getEntities(3)[0]), left, right, flush=True)
    assert len(left) == len(right) == 1
    cs, sn = np.cos(angle), np.sin(angle)
    T = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1]])
    TT = np.eye(4)
    TT[0:3, 0:3] = T
    gmsh.option.setNumber("Geometry.Tolerance", 3e-6)
    model.mesh.setPeriodic(2, right, left, TT.ravel())
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", h * 0.48)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 10)
    model.mesh.generate(3)
    tags, x, _ = model.mesh.getNodes()
    ids = np.zeros(int(tags.max()) + 1, dtype=np.int64)
    ids[tags] = np.arange(len(tags))
    t = ids[model.mesh.getElementsByType(4)[1].reshape(-1, 4)]
    master, sl, ma, _tr = model.mesh.getPeriodicNodes(2, right[0])
    gmsh.finalize()
    x = x.reshape(-1, 3)
    used = np.unique(t)
    rev = np.full(len(x), -1, dtype=int)
    rev[used] = np.arange(len(used))
    slave, master = rev[ids[sl]], rev[ids[ma]]
    assert len(slave) > 8 and min(slave) >= 0 and min(master) >= 0
    mesh = MeshTet(
        np.ascontiguousarray(x[used].T * 0.001), np.ascontiguousarray(rev[t].T)
    )
    assert np.max(np.abs(mesh.p[:, slave] - T @ mesh.p[:, master])) < 1e-7
    assert len(slave) == np.sum(
        abs(np.arctan2(mesh.p[1], mesh.p[0]) - angle / 2) < 1e-5
    )
    return mesh, slave, master, T


def reduce(n, slave, master, T, support, phase=1.0):
    # A row of M expresses an original displacement as a function of reduced DOFs.
    free = np.setdiff1d(np.arange(n), np.union1d(slave, support))
    ids = np.full(n, -1, dtype=int)
    ids[free] = np.arange(len(free))
    ix = ids[master] >= 0
    slave, master = slave[ix], master[ix]
    ii = (3 * free[:, None] + np.arange(3)).ravel()
    jj = np.arange(len(ii))
    I = [ii]
    J = [jj]
    V = [np.ones(len(ii))]
    for a, b in zip(*np.nonzero(T), strict=False):
        I.append(3 * slave + a)
        J.append(3 * ids[master] + b)
        V.append(np.full(len(slave), T[a, b] * phase))
    M = coo_matrix(
        (np.concatenate(V), (np.concatenate(I), np.concatenate(J))),
        shape=(3 * n, len(ii)),
    ).tocsr()
    assert M[(3 * support[:, None] + np.arange(3)).ravel()].nnz == 0
    return M, ii
