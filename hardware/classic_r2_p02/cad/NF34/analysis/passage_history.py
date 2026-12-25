"""Mean pressure loading and signed radial fluxes from a sampled extra turn.

Only for a single passage, where axial normals, radii and scalar pressure
are invariant under a common rotation of the grid. Units of phi are m³/s.
"""

import json

import numpy as np
from aeroload import values
from pack_flow import write
from walls import RHO, side


def sample(source, folder, out, steps, fractions):
    c = json.loads((source / "conditions.json").read_text())
    assert not (c.get("annulus") or c.get("gas"))
    n = c["n"]
    poly = folder / "constant/polyMesh"
    rotor, center, area = side(poly, "rotor")
    axial = area[:, 2] * RHO * n
    radius = np.hypot(center[:, 0], center[:, 1]) * 1000
    end = round(c["R"] + c["inset"], 6)
    edges = np.r_[0, np.arange(2.75, end - 0.45, 0.50), end]
    static, mid, base = side(poly, "stationary")
    under = np.isclose(mid[:, 2], -0.0004, rtol=0, atol=1e-9)
    assert np.any(under)
    weights = abs(base[under, 2])
    ne = values(poly / "neighbour", int)
    ow = values(poly / "owner", int)[: len(ne)]
    with np.load(source / "grid.npz") as data:
        loc = np.argwhere(data["ids"] >= 0)
        r, z = data["r"], data["z"]
    src = loc[ow].T
    dst = loc[ne].T
    height = (z[src[2]] + z[src[2] + 1]) / 2
    radial = {}
    for rad in (7, 10, 13, c["R"], end):
        j = np.argmin(abs(r - rad))
        subset = np.flatnonzero(
            (dst[0] == j) & (src[0] == j - 1) & (height > 0) & (height < c["roof"])
        )
        assert len(subset)
        radial[r[j]] = subset
    force = np.loadtxt(next((folder / "postProcessing/torque").glob("*/force.dat")))
    assert len(fractions) == len(steps) and len(force) % len(steps) == 0
    force = force.reshape(len(steps), -1, force.shape[1])[:, -1, :]
    loads, fluxes, control = [], [], []
    for j, (step, fraction) in enumerate(zip(steps, fractions, strict=True)):
        p = values(step / "p")
        load = p[rotor] * axial
        assert abs(float(step.name) - force[j, 0]) < 1e-9
        assert np.isclose(load.sum(), force[j, 6] * n, atol=1e-7, rtol=1e-5)
        bins = np.histogram(radius, weights=load, bins=edges)[0]
        assert np.isclose(bins.sum(), load.sum())
        loads.append(bins)
        control.append(
            {
                "fraction": fraction,
                "pressure_force_N": load.sum(),
                "viscous_force_N": force[j, 9] * n,
                "underside_Pa": np.average(-RHO * p[static[under]], weights=weights),
            }
        )
        phi = values(step / "phi") * n * 60000
        for station, mask in radial.items():
            q = phi[mask]
            fluxes.append(
                {
                    "fraction": fraction,
                    "r_mm": station,
                    "out_L_min": np.maximum(q, 0).sum(),
                    "return_L_min": -np.minimum(q, 0).sum(),
                    "net_L_min": q.sum(),
                    "specified_L_min": c["q"],
                }
            )
    out.mkdir(parents=True, exist_ok=True)
    write(out / "axial.csv", control)
    write(out / "flux.csv", fluxes)
    write(
        out / "load.csv",
        [
            {"r_inner_mm": a, "r_outer_mm": b, "axial_N": w}
            for a, b, w in zip(
                edges[:-1], edges[1:], np.mean(loads, axis=0), strict=True
            )
        ],
    )
