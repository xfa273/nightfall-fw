"""Static finite-rotation check of a cyclic fan mesh.

Linear T4 elements. The relative deformation is small even though the rim
rotation changes centrifugal stiffening. St Venant-Kirchhoff, SI. Prescribed
axial load per annulus remains fixed in space. No plasticity or slip. An
imposed interference is a sensitivity test, not a fitted-contact solution.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import pyamg
from aeroload import distribute
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import cg
from scipy.spatial import cKDTree
from sector import engaged_nodes, reduce
from skfem import MeshTet


def periodic(x, count):
    a = np.pi / count
    rot = np.array(
        [
            [np.cos(2 * a), -np.sin(2 * a), 0],
            [np.sin(2 * a), np.cos(2 * a), 0],
            [0, 0, 1],
        ]
    )
    phi = np.arctan2(x[:, 1], x[:, 0])
    master = np.flatnonzero(abs(phi + a) < 1e-5)
    slave = np.flatnonzero(abs(phi - a) < 1e-5)
    assert len(master) == len(slave) > 8
    dist, idx = cKDTree(x[slave]).query(x[master] @ rot.T)
    assert dist.max() < 1e-7 and len(np.unique(idx)) == len(master)
    return slave[idx], master, rot


class Wheel:
    def __init__(
        self, field, loads, E=1e9, nu=0.35, density=1190.0, bore=0.97, build_gap_mm=0.30
    ):
        with np.load(field, allow_pickle=False) as f:
            assert bool(f["cyclic"]) and f["load_file"].item() == loads.name
            self.x = f["xyz_mm"].T.copy() * 0.001
            self.t = f["tets"].T.copy()
            self.count = int(f["sector_copies"])
            self.rpm = float(f["rpm"])
            self.linear = f["displacement_mm"].T.copy() * 0.001
        self.mu = E / (2 * (1 + nu))
        self.la = 2 * self.mu * nu / (1 - 2 * nu)
        mesh = MeshTet(np.ascontiguousarray(self.x.T), np.ascontiguousarray(self.t.T))
        assert np.array_equal(self.t, mesh.t.T)
        r = np.linalg.norm(self.x[:, :2], axis=1)
        support = engaged_nodes(r, self.x[:, 2], bore, build_gap_mm)
        assert len(support) > 4
        self.fit = np.zeros_like(self.x)
        self.fit[support, :2] = self.x[support, :2] / r[support, None]
        self.pairs = periodic(self.x, self.count)
        self.support = support
        self.P, self.free = reduce(len(r), *self.pairs, support)
        surface = mesh.boundary_facets()
        nodes = mesh.facets[:, surface]
        z = self.x[:, 2]
        disk = z[r > r.max() - 0.0005].max()
        top = surface[
            np.all(z[nodes] >= disk - 1e-9, axis=0)
            & np.all(r[nodes] >= 0.002099, axis=0)
        ]
        self.air = distribute(loads, mesh, top, self.count)
        edges = self.x[self.t[:, 1:]] - self.x[self.t[:, :1]]
        self.vol = np.abs(np.linalg.det(edges)) / 6
        # rows a are the reference shape function gradients for node a.
        grad = np.linalg.inv(edges).transpose(0, 2, 1)
        self.G = np.concatenate([-grad.sum(axis=1, keepdims=True), grad], axis=1)
        assert np.allclose(np.einsum("eai,eaj->eij", self.x[self.t], self.G), np.eye(3))
        self.dm = density * self.vol
        self.dofs = (
            (3 * self.t[:, :, None] + np.arange(3)).reshape(-1, 12).astype(np.int32)
        )
        self.irow = np.repeat(self.dofs, 12, axis=1).ravel()
        self.icol = np.tile(self.dofs, (1, 12)).ravel()
        self.r = r
        self.B = np.zeros((3 * len(r), 6))
        for i in range(3):
            self.B[i::3, i] = 1.0
            self.B[i::3, 3:] = np.cross(np.eye(3)[i], self.x * 1e3)
        self.mc = (np.eye(4) + 1) / 20

    def stress(self, u):
        F = np.eye(3) + np.einsum("eai,eaj->eij", u[self.t], self.G)
        strain = 0.5 * (F.transpose(0, 2, 1) @ F - np.eye(3))
        S = 2 * self.mu * strain + self.la * strain.trace(axis1=1, axis2=2)[
            :, None, None
        ] * np.eye(3)
        return F, S

    def evaluate(self, u, rpm, air_scale, jac=True):
        F, S = self.stress(u)
        ax = (rpm * np.pi / 30) ** 2
        mass = self.dm[:, None, None] * self.mc[None]
        proj = np.diag([1, 1, 0])
        # Internal minus external resultants, all 4 nodes and all 3 components.
        force = self.vol[:, None, None] * (self.G @ (F @ S).transpose(0, 2, 1))
        force -= ax * (mass @ (self.x + u)[self.t] @ proj)
        residual = np.bincount(
            self.dofs.ravel(), weights=force.ravel(), minlength=self.x.size
        )
        residual[2::3] -= self.air * air_scale
        if not jac:
            return residual
        # K_ai,bk = g_aj dP_ij/dF_kl g_bl including geometric stiffness.
        q = self.G @ F.transpose(0, 2, 1)
        K = self.la * np.einsum("eai,ebk->eaibk", q, q)
        K += self.mu * np.einsum("ebi,eak->eaibk", q, q)
        K += self.mu * np.einsum(
            "eab,eik->eaibk",
            self.G @ self.G.transpose(0, 2, 1),
            F @ F.transpose(0, 2, 1),
        )
        K += np.einsum(
            "eab,ik->eaibk", self.G @ S @ self.G.transpose(0, 2, 1), np.eye(3)
        )
        K *= self.vol[:, None, None, None, None]
        K -= np.einsum("eab,ik->eaibk", mass * ax, proj)
        jacobian = coo_matrix(
            (K.ravel(), (self.irow, self.icol)), shape=(u.size, u.size)
        ).tocsr()
        return residual, jacobian

    def solve(self, rpm, interference_um=0, air_scale=1.0, maxiter=16):
        u = self.fit * (0.5e-6 * interference_um)
        base = None
        for step in range(maxiter):
            res, K = self.evaluate(u, rpm, air_scale)
            b = -self.P.T @ res
            norm = np.linalg.norm(b)
            if not step:
                base = norm or 1.0
            print(
                f"Newton {step} residual {norm:.5g} N relative {norm / base:.3g}",
                flush=True,
            )
            if norm <= 1e-8 * base:
                break
            A = (self.P.T @ K @ self.P).tocsr()
            if not step:
                # The linear small-strain tangent also preconditions later corrections.
                solver = pyamg.smoothed_aggregation_solver(
                    A.tobsr(blocksize=(3, 3)),
                    B=self.B[self.free],
                    smooth=("energy", {"degree": 2}),
                    max_coarse=150,
                )
                pre = solver.aspreconditioner()
            delta, info = cg(A, b, rtol=1e-8, M=pre, maxiter=600)
            assert info == 0
            u += (self.P @ delta).reshape((-1, 3))
        else:
            raise ArithmeticError("No static convergence")
        F, S = self.stress(u)
        J = np.linalg.det(F)
        assert J.min() > 0.90
        cauchy = (F @ S @ F.transpose(0, 2, 1)) / J[:, None, None]
        eig = np.linalg.eigvalsh(cauchy) * 1e-6
        pmax = eig[:, 2]
        vm = np.sqrt(0.5 * np.sum((eig - np.roll(eig, 1, axis=1)) ** 2, axis=1))
        outside = np.all(self.r[self.t] > 0.0021, axis=1)
        region = np.mean(self.r[self.t], axis=1)
        zforce = -self.count * self.air.sum() * air_scale
        data = {
            "rpm": rpm,
            "load_N": zforce,
            "interference_diametral_um": interference_um,
            "iterations": step,
            "residual_N": norm,
            "vanes": self.count,
            "tets": len(self.t),
            "peak_MPa": pmax.max(),
            "peak_outer_MPa": pmax[outside].max(),
            "peak_hub_MPa": pmax[region < 0.0013].max(),
            "peak_vm_MPa": vm.max(),
            "peak_vm_outer_MPa": vm[outside].max(),
            "peak_x_mm": float(self.x[self.t[pmax.argmax()]].mean(axis=0)[0] * 1e3),
            "peak_r_mm": float(region[pmax.argmax()] * 1e3),
            "p999_MPa": np.percentile(pmax, 99.9),
            "radius_growth_mm": 1e3
            * (np.linalg.norm((self.x + u)[:, :2], axis=1).max() - self.r.max()),
            "max_up_mm": 1e3 * u[:, 2].max(),
            "linear_max_up_mm": 1e3 * self.linear[:, 2].max(),
        }
        return data, u, pmax, vm

    def save(self, path, loads, data, u, pmax, vm):
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            path,
            xyz_mm=self.x.T * 1e3,
            displacement_mm=u.T * 1e3,
            tets=self.t.T,
            principal_MPa=pmax,
            vm_MPa=vm,
            cyclic=True,
            sector_copies=self.count,
            rpm=data["rpm"],
            load_file=loads.name,
            interference_um=data["interference_diametral_um"],
        )
        path.with_suffix(".json").write_text(json.dumps(data, indent=2) + "\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("field", type=Path)
    ap.add_argument("loads", type=Path)
    ap.add_argument("output", type=Path)
    ap.add_argument("--rpm", type=float)
    ap.add_argument("--air-scale", type=float, default=1.0)
    ap.add_argument("--fit-um", type=float, default=0.0)
    ap.add_argument("--build-gap-mm", type=float, default=0.30)
    ap.add_argument("--E-GPa", dest="E", type=float, default=1.0)
    a = ap.parse_args()
    rotor = Wheel(a.field, a.loads, a.E * 1e9, build_gap_mm=a.build_gap_mm)
    results = rotor.solve(
        a.rpm if a.rpm is not None else rotor.rpm, a.fit_um, a.air_scale
    )
    rotor.save(a.output, a.loads, *results)
    print(json.dumps(results[0], indent=2))
