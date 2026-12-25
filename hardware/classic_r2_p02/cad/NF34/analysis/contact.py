"""Frictionless compression-only support under the forward end of the Y plate.

No adhesive is assumed at the spacer. The two rear screws and the spacer
itself are fixed. Responses are condensed to the actual 3.5 x 2 mm overlap.
The dual nonnegative problem enforces a nonnegative local separation and a
nonnegative nodal reaction without a penalty stiffness. SI units internally.
"""

import argparse
from pathlib import Path

import numpy as np
from scipy.linalg import solve as solve_dense
from scipy.sparse.linalg import splu

from bracket import support_system
from electrical import save


def contact_solution(compliance, free_gap):
    # Active-set minimization of g.f + 0.5 f.C.f for f >= 0.
    # Pivot with the largest penetration, backing up to zero reaction if
    # an existing contact would go into tension. The static response has
    # very strong common modes, so check the primal and dual residuals.
    force = np.zeros_like(free_gap, dtype=float)
    active = np.zeros(len(force), dtype=bool)
    for _ in range(8 * len(force)):
        sep = free_gap + compliance @ force
        if min(sep) >= -1.0e-13:
            break
        pivot = np.argmin(sep)
        assert not active[pivot]
        active[pivot] = True
        while active.any():
            trial = np.zeros_like(force)
            trial[active] = solve_dense(
                compliance[np.ix_(active, active)], -free_gap[active], assume_a="pos"
            )
            neg = active & (trial < 0.0)
            if not neg.any():
                force = trial
                break
            alpha = np.min(force[neg] / (force[neg] - trial[neg]))
            force += alpha * (trial - force)
            active[neg & (force < 1e-13)] = False
            force[~active] = 0.0
    else:
        raise ValueError("Spacer active set did not converge")
    separation = free_gap + compliance @ force
    assert min(force) >= 0 and min(separation) > -1e-10
    assert np.max(abs(force * separation)) < 1e-11, (
        np.max(abs(force * separation)),
        min(separation),
        max(separation),
        min(free_gap),
        max(free_gap),
        force.sum(),
    )
    return force, separation


def solve(step, h, forces, gaps):
    mesh, K, f, fixed, pad, area = support_system(step, h, False, 1.0, 20.0)
    x, y, z = mesh.p * 1e3
    # Spacer top rectangle measured on Front-Spacer in NF34P-Mounted.step.
    overlap = (
        (np.abs(x) <= 1.75001) & (y >= 27.49999) & (y <= 29.50001) & np.isclose(z, 6.6)
    )
    free = np.setdiff1d(np.arange(K.shape[0]), fixed)
    assert len(free) % 3 == 0
    A = K[free, :][:, free].tocsc()
    tofree = np.full(len(f), -1, dtype=int)
    tofree[free] = np.arange(len(free))
    pins = tofree[3 * np.flatnonzero(overlap) + 2]
    seat = tofree[3 * np.flatnonzero(pad) + 2]
    assert min(pins) >= 0 and min(seat) >= 0 and len(pins) > 20
    print(f"free DOFs {len(free)}, contact {len(pins)}, pad {len(seat)}", flush=True)
    solver = splu(
        A,
        permc_spec="MMD_AT_PLUS_A",
        diag_pivot_thresh=0,
        options={"SymmetricMode": True},
    )
    print("factorized", solver.nnz, flush=True)
    ref = solver.solve(f[free])
    assert np.linalg.norm(A @ ref - f[free]) < 1e-7
    response = np.empty((len(pins), len(pins)))
    motion = np.empty((len(seat), len(pins)))
    for j in range(0, len(pins), 8):
        ids = pins[j : j + 8]
        rhs = np.zeros((len(free), len(ids)))
        rhs[ids, np.arange(len(ids))] = 1.0
        u = solver.solve(rhs)
        response[:, j : j + 8] = u[pins]
        motion[:, j : j + 8] = u[seat]
    assert np.max(abs(response - response.T)) < 1e-10
    response = 0.5 * (response + response.T)
    M = np.column_stack((np.ones(pad.sum()), x[pad], y[pad]))
    for load in forces:
        for gap in gaps:
            pressure, distance = contact_solution(
                response, ref[pins] * load + gap / 1e3
            )
            dz = (ref[seat] * load + motion @ pressure) * 1e3
            p = np.linalg.lstsq(M, dz, rcond=None)[0]
            rhs = f[free] * load
            rhs[pins] += pressure
            u = np.zeros_like(f)
            u[free] = solver.solve(rhs)
            residual = K @ u - f * load
            residual[free[pins]] -= pressure
            assert np.linalg.norm(residual[free]) < 1e-7
            assert abs(pressure.sum() + residual[2::3].sum() - load) < 1e-7
            assert np.allclose(u[free[seat]] * 1e3, dz, atol=1e-8)
            yield {
                "mesh_mm": h,
                "E_GPa": 20.0,
                "sheet_mm": 1.0,
                "nodes": len(x),
                "pad_mm2": area,
                "spacer_gap_mm": gap,
                "thrust_N": load,
                "front_reaction_N": pressure.sum(),
                "spacer_nodes": len(pins),
                "active_nodes": np.sum(pressure > 1e-9),
                "min_separation_mm": distance.min() * 1000,
                "max_separation_mm": distance.max() * 1000,
                "pad_drop_mm": -p[0],
                "tilt_rad": np.linalg.norm(p[1:]),
                "pad_deviation_mm": np.max(abs(dz - M @ p)),
                "residual_N": np.linalg.norm(residual[free]),
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--h", type=float, default=0.23)
    parser.add_argument("--forces", type=float, nargs="+", required=True)
    parser.add_argument(
        "--gaps",
        type=float,
        nargs="+",
        default=[0.0, 0.02, 0.05, 0.10, 0.20, 0.50, 1.0],
    )
    q = parser.parse_args()
    save(q.out, list(solve(q.step, q.h, q.forces, q.gaps)))
