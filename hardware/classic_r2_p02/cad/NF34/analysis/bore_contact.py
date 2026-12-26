"""Sensitivity of grip to *actual* shaft / bore interference and centrifugal expansion.

This is a small-strain cyclic elastic contact check, separate from the
prescribed-displacement spin cases. A rigid frictionless cylinder can push
but cannot pull the bore. Driven cases assume the available tangential and
axial tractions are shared in proportion to the normal reaction. The reported
friction ratio is then a necessary gross force ratio under this simplifying
assumption. It is not a slip limit or a recommended interference. The same
nominal bore mesh is used for all small diametral offsets.
"""

import argparse
import csv
from math import hypot
from pathlib import Path

import numpy as np
from contact import contact_solution
from electrical import save
from scipy.sparse import bsr_matrix
from scipy.sparse.linalg import splu
from sector import reduce
from spin import Wheel


def mechanical_demand(axial_N, torque_mNm, shaft_mm=1.00, depth_mm=2.42):
    if shaft_mm <= 0 or depth_mm <= 0:
        raise ValueError("Positive shaft dimensions required")
    tangential = 2 * torque_mNm / shaft_mm
    equivalent = hypot(tangential, axial_N)
    return {
        "tangential_N": tangential,
        "surface_force_N": equivalent,
        "mean_required_shear_MPa": equivalent / (np.pi * shaft_mm * depth_mm),
    }


def reduction(wheel):
    """Cartesian displacement from periodic cylindrical components.

    Radial translations of the entire rotor do not satisfy the cyclic symmetry.
    Remove only rigid axial translation and rigid rotation with two scalar
    gauges. The applied forces are self-equilibrating in both directions.
    """
    P, idx = reduce(len(wheel.r), *wheel.pairs, np.array([], dtype=int))
    master = idx[::3] // 3
    n = len(master)
    T = np.zeros((n, 3, 3))
    er = wheel.x[master, :2] / wheel.r[master, None]
    T[:, :2, 0] = er
    T[:, :2, 1] = np.column_stack((-er[:, 1], er[:, 0]))
    T[:, 2, 2] = 1
    B = bsr_matrix((T, np.arange(n), np.arange(n + 1)), shape=(3 * n, 3 * n))
    transform = (P @ B).tocsr()
    support = np.where(np.isin(master, wheel.support))[0]
    assert len(support) > 4
    radial = 3 * support
    gauge = radial[np.argmin(abs(wheel.x[master[support], 1]))] + np.array([1, 2])
    free = np.setdiff1d(np.arange(3 * n), gauge)
    assert np.allclose((transform[:, 2::3] @ np.ones(n)).reshape(-1, 3), [0, 0, 1])
    rotation = (transform[:, 1::3] @ wheel.r[master]).reshape((-1, 3))
    assert np.allclose(rotation, np.cross([0, 0, 1], wheel.x))
    return transform, master[support], radial, free, gauge


def load_basis(w, leading_mm=4.85, height_mm=0.75):
    """Full-wheel units: 54k rpm centrifugal, one N thrust, one mNm drag."""
    pure = -w.evaluate(np.zeros_like(w.x), 54000, 0.0, jac=False)
    pressure = np.zeros_like(w.x)
    pressure[:, 2] = w.air / (-w.air.sum() * w.count)
    # Approximate brake torque on the vane volume by a circumferential
    # body force proportional to local radius. Only its resultant is known.
    mass = np.bincount(w.t.ravel(), weights=np.repeat(w.dm / 4, 4), minlength=len(w.x))
    if min(leading_mm, height_mm) <= 0:
        raise ValueError("Positive vane dimensions required")
    mask = (w.r > leading_mm / 1000) & (w.x[:, 2] < height_mm / 1000)
    if not mask.any():
        raise ValueError("No blade volume in torque application region")
    drag = -(mask * mass)[:, None] * np.cross([0, 0, 1], w.x)
    drag *= -0.001 / (w.count * np.sum(np.cross(w.x, drag)[:, 2]))
    b = np.column_stack((pure, pressure.ravel(), drag.ravel()))
    assert np.allclose(b[2::3].sum(axis=0) * w.count, [0, -1, 0])
    ztorque = (w.x[:, 0] @ b[1::3] - w.x[:, 1] @ b[::3]) * w.count
    assert np.allclose(ztorque, [0, 0, -0.001], atol=1.0e-11)
    return b


class Condensed:
    """Compute bore compliance and radial responses by elastic reciprocity."""

    def __init__(self, w, leading_mm=4.85, height_mm=0.75, *, solver=None):
        self.count = w.count
        self.nodes = len(w.r)
        X, pins, radial, free, gauge = reduction(w)
        self.radius = np.mean(w.r[pins])
        assert np.max(abs(self.radius - w.r[pins])) < 5e-8
        _, K = w.evaluate(np.zeros_like(w.x), 0, 0)
        A = (X.T @ K @ X).tocsc()
        B = X.T @ load_basis(w, leading_mm, height_mm)
        del K
        print(f"free {len(free)}, contact {len(pins)}, gauges {gauge}", flush=True)
        reduced = A[free][:, free]
        if solver is None:
            solve = splu(
                reduced,
                permc_spec="MMD_AT_PLUS_A",
                diag_pivot_thresh=0,
                options={"SymmetricMode": True},
            )
        else:
            solve = solver(reduced, free)
        # The combined L + U count can exceed a signed 32-bit diagnostic.
        # Verify the solution using the force balance below.
        del reduced
        print("factorization complete", flush=True)
        base = np.zeros_like(B)
        base[free] = solve.solve(B[free])
        self.displacement = base[radial]
        pin_dof = radial[:, None] + np.arange(3)
        inverse = np.empty((len(radial), len(radial), 3))
        for j in range(0, len(radial), 6):
            loc = radial[j : j + 6]
            rhs = np.zeros((A.shape[0], len(loc)))
            rhs[loc, np.arange(len(loc))] = 1.0
            tmp = np.zeros_like(rhs)
            tmp[free] = solve.solve(rhs[free])
            inverse[j : j + 6] = tmp[pin_dof].transpose(2, 0, 1)
        C = inverse[:, :, 0]
        assert np.max(abs(C - C.T)) < 1e-10
        self.normal = 0.5 * (C + C.T)
        self.theta = inverse[:, :, 1]
        self.axial = inverse[:, :, 2]
        # Independent check: balanced 0.5 N thrust, 0.2 mNm loading.
        r = np.linspace(0.01, 0.04, len(pins))
        t = r / r.sum() * 0.2e-3 / (self.count * self.radius)
        z = r / r.sum() * 0.5 / self.count
        F = np.array([1.0, 0.5, 0.2])
        rhs = B @ F
        rhs[pin_dof] += np.column_stack((r, t, z))
        u = np.zeros_like(rhs)
        u[free] = solve.solve(rhs[free])
        assert np.linalg.norm(A @ u - rhs) < 1e-7
        pred = self.displacement @ F + self.normal @ r + self.theta @ t + self.axial @ z
        assert np.max(abs(u[radial] - pred)) < 1e-11

    def estimate(self, rpm, load_N, torque_mNm, difference_um):
        if min(rpm, load_N, torque_mNm) < 0:
            raise ValueError("Nonnegative speed and loads required")
        free = self.displacement @ [(rpm / 54000) ** 2, load_N, torque_mNm]
        opening = free - 0.5e-6 * difference_um
        tangent = torque_mNm * 1e-3 / self.radius
        weights = np.ones(len(free)) / len(free)
        for it in range(100):
            shares = (load_N * self.axial + tangent * self.theta) @ weights / self.count
            force, gap = contact_solution(self.normal, opening + shares)
            normal_N = force.sum() * self.count
            if normal_N < 1e-7 or load_N + tangent == 0:
                break
            target = force / force.sum()
            if np.max(abs(target - weights)) < 1e-8:
                break
            weights = 0.5 * (weights + target)
        else:
            # Near lift-off: the assumed traction sharing has no stable solution.
            return self.record(rpm, load_N, torque_mNm, difference_um, "indeterminate")
        out = self.record(
            rpm,
            load_N,
            torque_mNm,
            difference_um,
            "contact" if normal_N > 1e-7 else "open",
        )
        out.update(
            iterations=it + 1,
            normal_N=normal_N,
            nodes_in_contact=int((force > 1e-9).sum()),
            max_separation_um=1e6 * gap.max(),
            minimum_friction_ratio=hypot(load_N, tangent) / normal_N
            if normal_N > 1e-7
            else None,
        )
        return out

    def record(self, rpm, load_N, torque_mNm, diff, status):
        drift = 2e6 * self.displacement[:, 0] * (rpm / 54000) ** 2
        return {
            "rpm": rpm,
            "load_N": load_N,
            "torque_mNm": torque_mNm,
            "diametral_interference_um": diff,
            "state": status,
            "rotor_nodes": self.nodes,
            "bore_nodes_per_pitch": len(drift),
            "free_diameter_min_um": drift.min(),
            "free_diameter_max_um": drift.max(),
            "iterations": None,
            "normal_N": None,
            "nodes_in_contact": None,
            "max_separation_um": None,
            "minimum_friction_ratio": None,
        }


def study(path, inputs, primary="M150"):
    base = path / "Structure"
    common = path.parent if path.name == "Moving" else path
    if path.name == "Moving":
        from ranking import moving_table

        table = moving_table(common)
    else:
        with (path / "transient.csv").open(encoding="utf-8-sig") as stream:
            table = {r["case"]: r for r in csv.DictReader(stream)}
    samples = [(0.0, 0.0, 0.0)]
    demands = []
    for speed in (32, 50, 54, 67, 73):
        k = f"N{primary}R{speed}"
        r = table[k]
        n, a, t = float(r["rpm"]), -float(r["axial_N"]), float(r["torque_mNm"])
        if n != speed * 1000 or a <= 0 or t <= 0:
            raise ValueError(f"Check the shaft load for {k}")
        samples.extend([(n, 0.0, 0.0), (n, a, t)])
        demands.append(
            {
                "source": r["case"],
                "rpm": n,
                "load_N": a,
                "torque_mNm": t,
                **mechanical_demand(a, t),
            }
        )
    save(base / "shaft_demand.csv", demands)
    for f in inputs:
        with np.load(f, allow_pickle=False) as data:
            load = common / "Structure/Loads" / data["load_file"].item()
        model = Condensed(Wheel(f, load))
        rows = [
            model.estimate(*s, fit)
            for s in samples
            for fit in (0, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 20, 30)
        ]
        save(base / ("grip_" + f.stem + ".csv"), rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("fields", type=Path, nargs="+")
    ap.add_argument("--primary", default="M150")
    q = ap.parse_args()
    study(q.analysis, q.fields, q.primary)
