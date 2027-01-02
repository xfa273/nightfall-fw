"""Hub-clamped travelling waves about a deformed cyclic fan, in the rotor frame.

3D T4 consistent mass, tangent of spin.py including the displacement-dependent
centrifugal force, and Coriolis coupling. The modal truncation is checked by
changing the number of retained modes. No damping, bearing or mount modes,
fluid stiffness or forcing amplitudes. A frequency comparison is not a rating.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.linalg import eigvals
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import eigsh
from sector import reduce
from spin import Wheel


def mass_terms(wheel, rpm):
    J = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 0.0]])

    def mass(R):
        element = np.einsum("e,ab,ik->eaibk", wheel.dm, wheel.mc, R)
        return coo_matrix(
            (element.ravel(), (wheel.irow, wheel.icol)),
            shape=(wheel.x.size, wheel.x.size),
        ).tocsr()

    return mass(np.eye(3)), mass(2 * rpm * np.pi / 30 * J)


def frequencies(values, coriolis, k):
    eye = np.eye(k)
    gyro = coriolis[:k, :k]
    state = np.block([[np.zeros_like(eye), eye], [-np.diag(values[:k]), -gyro]])
    s = eigvals(state)
    assert np.abs(s.real).max() < 1.0e-4
    hz = s.imag / (2 * np.pi)
    pos = np.sort(hz[hz > 0])
    neg = np.sort(-hz[hz < 0])
    assert pos.size == neg.size == k
    return pos, neg


def solve(wheel, displacement, rpm, scale, orders, modes=10):
    if modes < 6:
        raise ValueError("Retain at least six modes per order")
    M, G = mass_terms(wheel, rpm)
    res, K = wheel.evaluate(displacement, rpm, scale)
    assert np.linalg.norm(wheel.P.T @ res) < 1.0e-6
    for m in orders:
        assert 0 <= m <= wheel.count // 2
        phase = np.real_if_close(np.exp(2j * np.pi * m / wheel.count)).item()
        P, _ = reduce(len(wheel.x), *wheel.pairs, wheel.support, phase)
        A = (P.conj().T @ K @ P).tocsc()
        B = (P.conj().T @ M @ P).tocsc()
        D = (P.conj().T @ G @ P).tocsc()
        vals, V = eigsh(A, k=modes, M=B, sigma=0, which="LM", tol=1.0e-8)
        idx = np.argsort(vals)
        vals, V = vals[idx], V[:, idx]
        assert min(vals) > 0
        assert np.linalg.norm(V.conj().T @ (B @ V) - np.eye(modes)) < 1.0e-5
        corr = V.conj().T @ (D @ V)
        assert np.linalg.norm(corr + corr.conj().T) < 1.0e-5
        pos, neg = frequencies(vals, corr, modes)
        p2, n2 = frequencies(vals, corr, modes // 2)
        if not rpm:
            assert np.allclose(pos, np.sqrt(vals) / (2 * np.pi))
        for j in range(3):
            row = {
                "rpm": rpm,
                "order": m,
                "branch": j + 1,
                "vanes": wheel.count,
                "modes": modes,
                "unperturbed_Hz": np.sqrt(vals[j]) / (2 * np.pi),
                "positive_Hz": pos[j],
                "negative_magnitude_Hz": neg[j],
                "truncation_delta_Hz": max(abs(p2[j] - pos[j]), abs(n2[j] - neg[j])),
                "static_pattern_m_Hz": rpm * m / 60,
            }
            yield row


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("linear", type=Path)
    p.add_argument("loads", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument(
        "--spin", type=Path, help="Additional finite-rotation NPZ with JSON sidecar"
    )
    p.add_argument("--orders", type=int, nargs="+")
    p.add_argument("--modes", type=int, default=10)
    a = p.parse_args()
    field = Wheel(a.linear, a.loads)
    rpm, scale = 0.0, 0.0
    u = np.zeros_like(field.x)
    if a.spin:
        config = json.loads(a.spin.with_suffix(".json").read_text())
        assert config["source"] == a.linear.stem
        assert config["modulus_GPa"] == 1.0 and config["interference_diametral_um"] == 0
        rpm, scale = config["rpm"], config["air_scale"]
        with np.load(a.spin, allow_pickle=False) as w:
            assert np.allclose(w["xyz_mm"].T, field.x * 1000)
            u = w["displacement_mm"].T * 0.001
    orders = a.orders if a.orders else list(range(field.count // 2 + 1))
    with a.output.open("w", newline="") as fp:
        for i, row in enumerate(solve(field, u, rpm, scale, orders, a.modes)):
            if not i:
                out = csv.DictWriter(fp, fieldnames=list(row))
                out.writeheader()
            out.writerow(row)
            if row["branch"] == 1:
                print(
                    row["order"],
                    round(row["positive_Hz"], 2),
                    round(row["negative_magnitude_Hz"], 2),
                    flush=True,
                )
