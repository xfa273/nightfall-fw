"""Optional second reduction of W011 bore compliance using node separators.

Reorder the unknowns with METIS, keep displacements of a node together,
and solve in that order with SuperLU. Compare with the released per-pitch
responses obtained from SuperLU's symmetric minimum-degree order. This
tests sensitivity to ordering and rounding. It is not an independent
material/contact model. Regeneration requires PyMetis and the six input
elastic fields. The delivered grip table can be read without PyMetis.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from bore_contact import Condensed
from contact_gap import data
from electrical import save
from placement_fit import STATIONS
from placement_grip import identity, values
from scipy.sparse.linalg import splu
from shaft_fit import FIELDS, recover
from spacer import ROTOR
from spin import Wheel


def block_order(free, inv):
    """Expand the inverse permutation on nodes to the reduced XYZ components."""
    nodes = np.asarray(free) // 3
    ranks = np.asarray(inv)
    if not (
        ranks.dtype.kind in "iu"
        and nodes.dtype.kind in "iu"
        and len(nodes)
        and np.array_equal(np.unique(nodes), np.arange(len(ranks)))
        and np.array_equal(np.sort(ranks), np.arange(len(ranks)))
        and np.all(np.diff(free) > 0)
    ):
        raise ValueError("Inconsistent gauge or node permutation")
    return np.argsort(ranks[nodes], kind="stable")


def order(matrix, free):
    import pymetis

    if matrix.shape != (len(free), len(free)):
        raise ValueError("Mismatched stiffness and free components")
    first = np.flatnonzero(np.r_[True, np.diff(free // 3) != 0])
    graph = matrix[first, :][:, first].tocsr()
    graph.data[:] = 1.0
    graph = graph.maximum(graph.T)
    graph.setdiag(0)
    graph.eliminate_zeros()
    graph.sort_indices()
    edges = pymetis.CSRAdjacency(
        graph.indptr.astype(np.int64), graph.indices.astype(np.int64)
    )
    permutation, inverse = map(
        np.asarray, pymetis.nested_dissection(edges, options=pymetis.Options(seed=42))
    )
    if not np.array_equal(permutation[inverse], np.arange(len(first))):
        raise ValueError("Invalid node separators")
    return block_order(free, inverse)


class Checked:
    def __init__(self, matrix, indices):
        self.matrix = matrix
        self.p = indices
        self.inverse = np.argsort(indices)
        a = matrix[indices, :][:, indices].tocsc()
        a.sort_indices()
        self.lu = splu(
            a,
            permc_spec="NATURAL",
            diag_pivot_thresh=0.0,
            options={"SymmetricMode": True},
        )
        self.residual = 0.0
        self.nrhs = 0

    def solve(self, b):
        x = self.lu.solve(b[self.p])[self.inverse]
        scale = np.maximum(np.linalg.norm(b, axis=0), 1.0e-12)
        rel = float(np.max(np.linalg.norm(self.matrix @ x - b, axis=0) / scale))
        if not np.isfinite(rel) or rel > 1.0e-6:
            raise ArithmeticError("Bore flexibility residual too large")
        self.residual = max(self.residual, rel)
        self.nrhs += 1 if b.ndim == 1 else b.shape[1]
        return x


def compare(a, b):
    if not a or len(a) != len(b):
        raise ValueError("Different numbers of fit conditions")
    columns = (
        "state",
        "nodes_in_contact",
        "rpm",
        "E_GPa",
        "mesh_um",
        "diametral_interference_um",
    )
    diff = {}
    for x, y in zip(a, b, strict=True):
        if any(x[v] != y[v] for v in columns):
            raise ValueError("Contact state differs after reordering")
        for key, tag in (
            ("normal_N", "normal_N"),
            ("minimum_friction_ratio", "ratio"),
            ("max_separation_um", "separation_um"),
        ):
            if x[key] is None or y[key] is None:
                if x[key] != y[key]:
                    raise ValueError("Indeterminate contact on one solution")
                continue
            e = abs(x[key] - y[key])
            if not np.isfinite(e) or e >= 1.0e-5:
                raise ArithmeticError("Excessive sensitivity to reordering")
            diff[tag] = max(e, diff.get(tag, 0.0))
    return {"max_abs_" + k: v for k, v in diff.items()}


def audit(root, fields, k, h, mesh, flow):
    name = f"AAvg{k}h{h}"
    load = root / "Structure/Loads" / mesh["load"]
    info = identity(k, h, mesh, load)
    saved = recover(root / "Structure/Bore/Placement" / (name + ".npz"), info)
    wheel = Wheel(fields / (name + ".npz"), load, build_gap_mm=info["build_gap_mm"])
    if wheel.rpm != mesh["rpm"] or wheel.count != 14:
        raise ValueError("Unexpected rotor field")
    solvers = []

    def factory(a, free):
        engine = Checked(a, order(a, free))
        solvers.append(engine)
        return engine

    alternative = Condensed(wheel, 5.25, 0.82, solver=factory)
    (solver,) = solvers
    if solver.nrhs != len(saved.normal) + 4:
        raise ValueError("Incomplete contact response check")
    residual = solver.residual
    nrhs = solver.nrhs
    solvers.clear()
    del solver, wheel
    relative = {}
    for field in FIELDS:
        x, y = getattr(saved, field), getattr(alternative, field)
        e = float(np.linalg.norm(x - y) / np.linalg.norm(x))
        if not np.isfinite(e) or e >= 1.0e-5:
            raise ArithmeticError("Check the elastic basis and geometry")
        relative["relative_" + field] = e
    a, b = (list(values(k, h, info, model, flow)) for model in (saved, alternative))
    return {
        "case": k,
        "mesh_um": h,
        "contact_nodes": len(saved.normal),
        "tested_rhs": nrhs,
        "max_relative_residual": residual,
        **relative,
        "number_of_fits": len(a),
        **compare(a, b),
    }


def study(root, fields):
    index = json.loads((root / "cases.json").read_text())["structure"]
    table = {r["case"]: r for r in data(root / "Moving/transient.csv")}
    rows = []
    for h in sorted(ROTOR, reverse=True):
        for k in STATIONS:
            row = audit(root, fields, k, h, index[f"AAvg{k}h{h}"], table[k])
            print(row, flush=True)
            rows.append(row)
    if sum(r["number_of_fits"] for r in rows) != 50:
        raise ArithmeticError("Fifty grip estimates expected")
    save(root / "Moving/Placement/contact_check.csv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument(
        "--fields", type=Path, required=True, help="Directory of AAvg...npz solutions"
    )
    study(**vars(parser.parse_args()))
