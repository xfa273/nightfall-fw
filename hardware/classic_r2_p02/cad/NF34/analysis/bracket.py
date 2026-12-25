"""Unit-load deflection of the separate Y-shaped fan support. No hardware access.

Input: one solid from the mounted STEP, with the pocket floor at Z=0 mm.
The motor seating plane is fitted to the loaded nodes. No motor stiffness,
play, adhesive compliance, operating temperature or support motion is inferred.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pyamg
from scipy.sparse.linalg import cg
from skfem import Basis, ElementTetP1, ElementVector, asm, condense
from skfem.models.elasticity import lame_parameters, linear_elasticity

from fea import mesh_step


def support_system(step, h, nose, thickness, E_GPa):
    m = mesh_step(step, h)
    x, y, z = m.p * 1e3
    assert np.allclose([x.min(), x.max(), z.min(), z.max()], [-18.5, 18.5, 6.6, 7.6])
    # A midsurface-preserving stretch is sufficient to vary sheet stiffness.
    m.p[2] = ((z - 7.1) * thickness + 7.1) / 1000
    r = np.hypot(x, y)
    at_top, at_bottom = np.isclose(z, 7.6), np.isclose(z, 6.6)
    ears = np.hypot(abs(x) - 17, y + 9.75) < 1.50
    held = ears & (at_bottom | at_top)
    if nose:
        held |= at_bottom & (y >= 27.56)
    pad = at_top & (r <= 3.5001)
    assert (held & ears).sum() > 10 and pad.sum() > 25
    if nose:
        assert (held & ~ears).sum() > 6
    basis = Basis(m, ElementVector(ElementTetP1()), intorder=2)
    K = asm(linear_elasticity(*lame_parameters(E_GPa * 1e9, 0.20)), basis)
    boundary = m.boundary_facets()
    facets = m.facets[:, boundary].T
    facets = facets[pad[facets].all(axis=1)]
    tri = m.p.T[facets]
    a, b, c = tri.transpose(1, 0, 2)
    area = 0.5 * np.abs(np.cross(b - a, c - a)[:, 2])
    assert 0.88 < area.sum() * 1e6 / (np.pi * (3.5**2 - 1.1**2)) < 1.05
    f = np.zeros(basis.N)
    f[2::3] = -np.bincount(
        facets.ravel(), weights=np.repeat(area / area.sum() / 3, 3), minlength=len(r)
    )
    fixed = basis.get_dofs(nodes=np.flatnonzero(held)).all()
    return m, K, f, fixed, pad, area.sum() * 1e6


def unit_load(step, h=0.32, nose=True, thickness=1.0, E_GPa=20.0):
    m, K, f, fixed, pad, loaded_mm2 = support_system(step, h, nose, thickness, E_GPa)
    x, y, _z = m.p * 1e3
    A, b, u, I = condense(K, f, D=fixed)
    B = np.zeros((K.shape[0], 6))
    for i in range(3):
        B[i::3, i] = 1
        B[i::3, 3:] = np.cross(np.eye(3)[i], m.p.T * 1e3)
    pc = pyamg.smoothed_aggregation_solver(
        A.tobsr(blocksize=(3, 3)),
        B=B[I],
        smooth=("energy", {"degree": 2}),
        max_coarse=150,
    )
    v, info = cg(A, b, rtol=1e-8, M=pc.aspreconditioner(), maxiter=550)
    assert info == 0
    u[I] = v
    assert np.isclose((K @ u - f)[2::3].sum(), 1.0, atol=1e-6)
    M = np.column_stack([np.ones(pad.sum()), x[pad], y[pad]])
    dz = u[2::3][pad] * 1e3
    coefficients = np.linalg.lstsq(M, dz, rcond=None)[0]
    return {
        "front_bond": nose,
        "mesh_mm": h,
        "sheet_mm": thickness,
        "E_GPa": E_GPa,
        "nodes": len(x),
        "loaded_mm2": loaded_mm2,
        "down_mm_N": -coefficients[0],
        "slope_x_rad_N": coefficients[1],
        "slope_y_rad_N": coefficients[2],
        "tilt_rad_N": np.linalg.norm(coefficients[1:]),
        "pad_deviation_mm_N": abs(dz - M @ coefficients).max(),
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("step", type=Path)
    ap.add_argument("--h", type=float, default=0.32)
    ap.add_argument("--thickness", type=float, default=1)
    ap.add_argument("--E-GPa", type=float, default=20)
    ap.add_argument("--no-nose", dest="nose", action="store_false")
    ap.add_argument("--output", type=Path)
    opts = vars(ap.parse_args())
    output = opts.pop("output")
    result = json.dumps(unit_load(**opts), indent=2)
    print(result)
    if output:
        output.write_text(result + "\n")
