"""Axial angular-momentum budget at an integer-turn output, in mN m.

Input is the moment of the rotor walls on the fluid. A positive receiver
moment goes to fixed walls, net exhaust convection is signed outwards.
The residual also includes unsteady storage, open-boundary viscous tractions
and spatial/time/AMI error. No correction is made to the measured torque.
Flat periodic sectors use the full-wheel multiplier for axial components.
"""

import argparse
import json
import tempfile
from pathlib import Path

import numpy as np
from aeroload import values
from pack_flow import write
from walls import RHO, patch, post, side, wall


def audit(d):
    spec = json.loads((d / "conditions.json").read_text())
    assert spec["unsteady"] > 0 and not spec.get("gas")
    assert np.isclose(spec["periods"], round(spec["periods"]))
    assert not spec.get("tet_mm")
    repeat = 1 if spec.get("annulus") else spec["n"]
    factor = repeat * RHO * 1000
    poly = d / "constant/polyMesh"
    with tempfile.TemporaryDirectory() as scratch:
        final = post(d, Path(scratch))
        # Check that the frozen reference coordinates are valid after an
        # integer number of turns in the moving-grid continuations.
        moved = final / "polyMesh/points"
        if moved.is_file():
            assert np.allclose(
                values(moved), values(poly / "points"), atol=3e-8, rtol=0
            )
        rows = wall(d, final)
        shaft = rows[0]["total_mNm"]
        assert shaft > 0
        owner, center, area = side(poly, "stationary")
        p = values(final / "p")[owner]
        shear = patch(final / "wallShearStress", "stationary", len(owner)).reshape(
            -1, 3
        )
        pressure = factor * np.sum(p * np.cross(center, area)[:, 2])
        visc = -factor * np.sum(
            np.linalg.norm(area, axis=1) * np.cross(center, shear)[:, 2]
        )
        out = {}
        for name in ("inlet", "outlet"):
            _, center, _ = side(poly, name)
            phi = patch(final / "phi", name, len(center))
            vel = patch(final / "U", name, len(center)).reshape(-1, 3)
            assert len(center) == len(phi) == len(vel)
            out[name] = factor * np.sum(phi * np.cross(center, vel)[:, 2])
    other = shaft - pressure - visc - sum(out.values())
    return rows, {
        "case": d.name,
        "rpm": spec["rpm"],
        "shaft_last_mNm": shaft,
        "fixed_pressure_mNm": pressure,
        "fixed_viscous_mNm": visc,
        "inlet_flux_mNm": out["inlet"],
        "outlet_flux_mNm": out["outlet"],
        "unresolved_mNm": other,
        "unresolved_pct": other * 100 / shaft,
    }


def collect(folder, cases):
    metrics, audits = [], []
    for d in cases:
        rows, a = audit(d)
        metrics.extend(rows)
        audits.append(a)
    folder.mkdir(exist_ok=True, parents=True)
    write(folder / "walls.csv", metrics)
    write(folder / "moment_balance.csv", audits)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("cases", nargs="+", type=Path)
    cmd = ap.parse_args()
    collect(cmd.folder, cmd.cases)
