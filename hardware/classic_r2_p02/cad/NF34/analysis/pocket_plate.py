"""Local compliance of the pocket floor from the two faces of the main plate.

The model covers the 0.40 mm annulus only, not the frame. At the 7 mm eye
the edge is free. At r=17 mm use either a pinned or a clamped edge. Outer
support translation and tilt, membrane forces, anisotropy, bearing play,
loads on the rest of the machine and feedback to the air are excluded.
Positive displacement is toward the track (away from the rotor).

Kirchhoff plate equations in polar coordinates, e.g. Wierzbicki §6.2:
https://eng.libretexts.org/Bookshelves/Mechanical_Engineering/Structural_Mechanics_%28Wierzbicki%29/06%3A_Bending_Response_of_Plates_and_Optimum_Design/6.02%3A_Deflections_of_Circular_Plates
"""

import argparse
import json
from math import log, pi
from pathlib import Path

import numpy as np
from aeroload import values
from electrical import save


def field(case):
    """Area-mean load per CFD ring at the last stored angle. Incompressible."""
    cfg = json.loads((case / "conditions.json").read_text())
    last = max(case.glob("0.*/p"), key=lambda p: float(p.parent.name))
    if not np.isclose(float(last.parent.name), cfg["unsteady"] * cfg["dt"], rtol=1e-5):
        raise ValueError(f"{case}: incomplete field")
    wall = last.read_text().split("\n    stationary\n", 1)[1].split("}")[0]
    if "zeroGradient" not in wall:
        raise ValueError("Need the stationary face pressure")
    pressure = values(last) * 1.20
    with np.load(case / "grid.npz") as grid:
        r, th, cells, z = (grid[key] for key in ("r", "th", "ids", "z"))
    if cells.max() + 1 != len(pressure):
        raise ValueError("Grid and pressure field do not match")

    def index(points, x):
        (i,) = np.flatnonzero(np.isclose(points, x, atol=1e-7))
        return i

    eye, lip = index(r, 7.0), index(r, 17.0)
    lo, hi = index(z, -0.40), index(z, 0.0)
    solid = cells[eye:lip]
    if not np.all(solid[:, :, lo:hi] < 0) or solid[:, :, [lo - 1, hi]].min() < 0:
        raise ValueError("Expected a continuous plate between two fluid regions")
    xy = r[eye : lip + 1, None] * np.exp(1j * th[eye : lip + 1])
    quad = np.stack((xy[:-1, :-1], xy[1:, :-1], xy[1:, 1:], xy[:-1, 1:]))
    area = 0.5 * np.imag(quad.conj() * np.roll(quad, -1, axis=0)).sum(axis=0)
    area *= 1 if cfg.get("annulus") else cfg["n"]
    if np.min(area) <= 0 or not np.isclose(area.sum(), pi * (17**2 - 7**2), rtol=0.001):
        raise ValueError("Check plate area")

    def radial(i):
        return np.average(pressure[solid[:, :, i]], weights=area, axis=1)

    return r[eye : lip + 1], radial(hi), radial(lo - 1), area.sum(axis=1)


def step(start, end, state, p):
    """Integrate (w, w', u=laplacian(w), r*u') for constant p=load/D."""
    w, theta, u, shear = state
    a, b = start, end
    a2, b2 = a * a, b * b
    diff = b2 - a2
    t = log(b / a)
    g = shear - p * a2 / 2
    h = u - p * a2 / 4
    c = a * theta - (h / 2 - g / 4) * a2 - p * a2**2 / 16
    return (
        w + c * t + h * diff / 4 + g * (b2 * t - diff) / 4 + p * diff * (a2 + b2) / 64,
        c / b + h * b / 2 + g * b * (t / 2 - 1 / 4) + p * b**3 / 16,
        h + g * t + p * b2 / 4,
        shear + p * diff / 2,
    )


def plate(r, dp_pa, E_GPa=20.0, t_mm=0.4, nu=0.3, fixed=True):
    """Piecewise exact solution. Units are N and mm internally."""
    r, dp = np.asarray(r, float), np.asarray(dp_pa, float)
    if not (
        r.ndim == dp.ndim == 1
        and len(r) == len(dp) + 1
        and len(dp)
        and np.all(np.isfinite(r))
        and np.all(np.isfinite(dp))
        and r[0] > 0
        and np.min(np.diff(r)) > 0
        and min(t_mm, E_GPa) > 0
        and -1 < nu < 0.5
    ):
        raise ValueError("Invalid annulus, load or material")
    D = E_GPa * 1e3 * t_mm**3 / (12 * (1 - nu**2))
    loads = dp * 1e-6 / D

    def propagate(slope, q):
        # Free edge means radial moment and Kirchhoff shear both vanish.
        states = [(0, slope, (1 - nu) * slope / r[0], 0)]
        for a, b, p in zip(r[:-1], r[1:], q, strict=True):
            states.append(step(a, b, states[-1], p))
        return np.asarray(states)

    def residual(states):
        _, theta, u, _ = states[-1]
        return theta if fixed else u - (1 - nu) * theta / r[-1]

    base = propagate(0.0, loads)
    unit = propagate(1.0, np.zeros_like(loads))
    node = base - unit * residual(base) / residual(unit)
    w, theta, u, shear = node.T
    w = w - w[-1]
    radial = D * (u - (1 - nu) * theta / r)
    hoop = D * (nu * u + (1 - nu) * theta / r)
    force = pi * np.sum(np.diff(r**2) * dp) * 1e-6
    assert np.isclose(2 * pi * D * shear[-1], force, atol=1e-10)
    assert abs(residual(node)) < 1e-10 and abs(radial[0]) < 1e-9
    return w, radial, hoop, force


def study(target, cases):
    loads, displacements, summary = [], [], []
    for case in cases:
        r, upper, lower, a = field(case)
        delta = upper - lower
        for i in range(len(a)):
            loads.append(
                {
                    "case": case.name,
                    "inner_mm": r[i],
                    "outer_mm": r[i + 1],
                    "CFD_area_mm2": a[i],
                    "p_above_Pa": upper[i],
                    "p_below_Pa": lower[i],
                    "down_Pa": delta[i],
                }
            )
        for E in (20, 70):
            for fixed in (True, False):
                w, mr, mt, down = plate(r, delta, E_GPa=E, fixed=fixed)
                key = {
                    "case": case.name,
                    "E_GPa_assumed": E,
                    "thickness_mm": 0.4,
                    "nu": 0.30,
                    "rim": "fixed" if fixed else "pinned",
                }
                summary.append(
                    {
                        **key,
                        "annulus_N": down,
                        "face_sum_N": float(a @ delta) * 1e-6,
                        "eye_down_mm": w[0],
                        "min_down_mm": min(w),
                        "max_down_mm": max(w),
                        "maximum_abs_w_over_t": max(abs(w)) / 0.40,
                    }
                )
                for i, radius in enumerate(r):
                    displacements.append(
                        {
                            **key,
                            "r_mm": radius,
                            "down_mm": w[i],
                            "Mr_N": mr[i],
                            "Mtheta_N": mt[i],
                        }
                    )
    save(target / "loads.csv", loads)
    save(target / "deflection.csv", displacements)
    save(target / "summary.csv", summary)
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("target", type=Path)
    ap.add_argument("cases", nargs="+", type=Path)
    study(**vars(ap.parse_args()))
