"""Stationary hub-clamped natural frequencies. No spin or dynamic speed rating."""

import argparse
from pathlib import Path

import numpy as np
from scipy.sparse.linalg import eigsh
from sector import reduce, sector
from skfem import Basis, BilinearForm, ElementTetP1, ElementVector, asm
from skfem.helpers import dot
from skfem.models.elasticity import lame_parameters, linear_elasticity


def modes(step, h, orders, bore, vanes=12):
    mesh, slave, master, transform = sector(step, h, angle=2 * np.pi / vanes)
    x, y, z = mesh.p
    rad = np.hypot(x, y)
    support = np.flatnonzero(
        (rad <= (bore * 0.5 + 0.0001) * 0.001) & (z >= 0.00330 - 1e-9)
    )
    assert len(support) > 4
    basis = Basis(mesh, ElementVector(ElementTetP1()), intorder=2)

    @BilinearForm
    def mass(u, v, w):
        return 1190.0 * dot(u, v)

    la, mu = lame_parameters(1.0e9, 0.35)
    K = asm(linear_elasticity(la, mu), basis)
    M = asm(mass, basis)
    print("sector tets", len(mesh.t.T), "support nodes", len(support), flush=True)
    for order in orders:
        # The two signs of each inter-sector phase are conjugates at zero speed.
        assert 0 <= order <= vanes // 2
        phase = np.real_if_close(np.exp(1j * order * 2 * np.pi / vanes)).item()
        P, _ = reduce(len(x), slave, master, transform, support, phase)
        A = (P.conj().T @ K @ P).tocsc()
        B = (P.conj().T @ M @ P).tocsc()
        values, vec = eigsh(A, 3, M=B, sigma=0, which="LM", tol=1e-7)
        assert min(values) > 0
        resid = np.linalg.norm(A @ vec - (B @ vec) * values, axis=0)
        assert np.max(resid / np.linalg.norm(A @ vec, axis=0)) < 1e-5
        freq = np.sqrt(values) / (2 * np.pi)
        disp = P @ vec[:, 0]
        vertical = np.zeros_like(disp)
        vertical[2::3] = disp[2::3]
        axial = np.vdot(vertical, M @ vertical).real / np.vdot(disp, M @ disp).real
        print(
            "order", order, "Hz", freq, "first mode axial fraction", axial, flush=True
        )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for modal checks.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("step", type=Path)
    ap.add_argument("--h", type=float, default=0.45)
    ap.add_argument("--orders", nargs="+", type=int, default=list(range(7)))
    ap.add_argument("--bore", type=float, default=1.03)
    ap.add_argument(
        "--vanes",
        type=int,
        choices=range(6, 25),
        default=12,
        help="Blade count for the cyclic model",
    )
    modes(**vars(ap.parse_args()))
