"""Linear elastic check of an isolated fan. SI units after STEP meshing."""

import argparse
from pathlib import Path

import gmsh
import numpy as np
import pyamg
from scipy.sparse.linalg import cg
from sector import engaged_nodes
from skfem import (
    Basis,
    ElementTetP1,
    ElementVector,
    FacetBasis,
    LinearForm,
    MeshTet,
    asm,
    condense,
)
from skfem.models.elasticity import lame_parameters, linear_elasticity


def mesh_step(step, h):
    gmsh.initialize()
    gmsh.option.setNumber("General.NumThreads", 2)
    gmsh.option.setNumber("General.Verbosity", 2)
    model = gmsh.model
    model.occ.importShapes(str(step))
    model.occ.synchronize()
    assert len(model.getEntities(3)) == 1
    gmsh.option.setNumber("Mesh.MeshSizeMax", h)
    gmsh.option.setNumber("Mesh.MeshSizeMin", h * 0.48)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 10)
    model.mesh.generate(3)
    tags, x, _ = model.mesh.getNodes()
    ids = np.zeros(int(tags.max()) + 1, dtype=np.int64)
    ids[tags] = np.arange(len(tags))
    t = ids[model.mesh.getElementsByType(4)[1].reshape(-1, 4)]
    gmsh.finalize()
    return MeshTet(
        np.ascontiguousarray(x.reshape(-1, 3).T * 0.001), np.ascontiguousarray(t.T)
    ).remove_unused_nodes()


def check(
    step,
    h,
    rpm,
    pressure,
    bore,
    cyclic=False,
    output=None,
    load_map=None,
    vanes=12,
    offset_deg=0.0,
    build_gap_mm=0.30,
):
    if cyclic:
        from sector import reduce, sector

        mesh, slave, master, transform = sector(
            step, h, angle=2 * np.pi / vanes, offset_deg=offset_deg
        )
    else:
        mesh = mesh_step(step, h)
    copies = vanes if cyclic else 1
    x, y, z = mesh.p
    print(mesh, flush=True)
    rad = np.hypot(x, y)
    basis = Basis(mesh, ElementVector(ElementTetP1()), intorder=2)
    # Rigid support only on shaft engagement. 4 mm from motor face through 1 mm FR4.
    support = engaged_nodes(rad, z, bore, build_gap_mm)
    assert len(support) > (4 if cyclic else 20)
    fixed = basis.get_dofs(nodes=support).all()
    # Entire annular top face loaded down, without any pressure recovery.
    boundary = mesh.boundary_facets()
    nodes = mesh.facets[:, boundary]
    # Z of the flat outer disc is the highest point beyond the hub blend.
    zdisc = z[rad > rad.max() - 0.0005].max()
    top = boundary[
        np.all(z[nodes] >= zdisc - 1e-9, axis=0)
        & np.all(rad[nodes] >= 2.099e-3, axis=0)
    ]
    fb = FacetBasis(mesh, basis.elem, facets=top)
    la, mu = lame_parameters(1.0e9, 0.35)
    om = rpm * np.pi / 30

    @LinearForm
    def rot(v, w):
        return 1190 * om**2 * (v[0] * w.x[0] + v[1] * w.x[1])

    @LinearForm
    def load(v, w):
        return -v[2] * w.n[2]

    K = asm(linear_elasticity(la, mu), basis)
    unit = asm(load, fb)
    projected = -copies * unit[2::3].sum()
    f = asm(rot, basis)
    if load_map:
        from aeroload import distribute

        f[2::3] += distribute(load_map, mesh, top, copies)
    else:
        f += (300.0 if pressure is None else pressure) * unit
    print(
        "volume mm3",
        copies * basis.dx.sum() * 1e9,
        "projected mm2",
        projected * 1e6,
        "Fz",
        copies * f[2::3].sum(),
        "support nodes",
        len(support),
        flush=True,
    )
    expected = np.pi * (rad.max() ** 2 - 0.0021**2)
    assert abs(projected / expected - 1) < 0.01
    if cyclic:
        P, I = reduce(len(x), slave, master, transform, support)
        A, b = (P.T @ K @ P).tocsr(), P.T @ f
    else:
        A, b, u, I = condense(K, f, D=fixed)
    B = np.zeros((K.shape[0], 6))
    for i in range(3):
        B[i::3, i] = 1.0
        B[i::3, 3:] = np.cross(np.eye(3)[i], mesh.p.T * 1000)
    solver = pyamg.smoothed_aggregation_solver(
        A.tobsr(blocksize=(3, 3)),
        B=B[I],
        smooth=("energy", {"degree": 2}),
        max_coarse=150,
    )
    reduced, info = cg(A, b, rtol=1e-8, M=solver.aspreconditioner(), maxiter=350)
    if cyclic:
        u = P @ reduced
    else:
        u[I] = reduced
    print(
        "CG info",
        info,
        "resid",
        np.linalg.norm(A @ u[I] - b) / np.linalg.norm(b),
        flush=True,
    )
    assert info == 0
    grad = basis.interpolate(u).grad[:, :, :, 0].transpose((2, 0, 1))
    strain = 0.5 * (grad + grad.transpose(0, 2, 1))
    stress = 2 * mu * strain + la * np.trace(strain, axis1=1, axis2=2)[
        :, None, None
    ] * np.eye(3)
    pmax = np.linalg.eigvalsh(stress)[:, -1] * 1e-6
    dr = (u[0::3] * x + u[1::3] * y) / rad
    print(
        "radial max mm",
        dr.max() * 1e3,
        "axial range mm",
        u[2::3].min() * 1e3,
        u[2::3].max() * 1e3,
    )
    print(
        "tension MPa [99,99.9,100] (element count)",
        np.percentile(pmax, [99, 99.9, 100]),
    )
    print("peak xyz mm", mesh.p[:, mesh.t[:, pmax.argmax()]].mean(axis=1) * 1000)
    print("outboard tension peak MPa", pmax[np.all(rad[mesh.t] > 0.002, axis=0)].max())
    if output is not None:
        np.savez_compressed(
            output,
            xyz_mm=mesh.p * 1e3,
            displacement_mm=u.reshape(-1, 3).T * 1e3,
            tets=mesh.t,
            principal_MPa=pmax,
            cyclic=cyclic,
            sector_copies=copies,
            rpm=rpm,
            pressure=(300.0 if pressure is None else pressure)
            if not load_map
            else np.nan,
            load_file=load_map.name if load_map else "",
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("step", type=Path)
    ap.add_argument("--h", type=float, default=0.38)
    ap.add_argument("--rpm", type=float, default=12000.0)
    load = ap.add_mutually_exclusive_group()
    load.add_argument("--pressure", type=float, help="Uniform load in Pa (default 300)")
    load.add_argument(
        "--load-map", type=Path, help="Optional radial force CSV from aeroload.py"
    )
    ap.add_argument("--bore", type=float, default=1.03)
    ap.add_argument("--build-gap-mm", type=float, default=0.30)
    ap.add_argument(
        "--offset-deg",
        type=float,
        default=0.0,
        help="Rotate the part before cutting one sector",
    )
    ap.add_argument(
        "--vanes",
        type=int,
        choices=range(6, 25),
        default=12,
        help="Blade count for the cyclic model",
    )
    ap.add_argument(
        "--cyclic",
        action="store_true",
        help="Use one periodic sector of the specified wheel",
    )
    ap.add_argument(
        "--output", type=Path, help="Optional NPZ for displacement and principal stress"
    )
    if not __debug__:
        raise RuntimeError("Enable Python assertions for analysis checks.")
    check(**vars(ap.parse_args()))
