"""Bound the sweep of the loaded linear-tetrahedral NF34 rotors in mm.

All nodes move into a convex cylinder. Linear interpolation puts every element
inside it, and the bound is unchanged by rotation about the nominal shaft.
These are clearances to an ideal cylinder, not measured machine tolerances.
"""

import argparse
import csv
from pathlib import Path

import numpy as np

LOADS = {
    "U34DenseWideShoulder.csv": ("NF34E", 14, 31000),
    "U34Shoulder.csv": ("NF34U", 12, 31000),
    "R34Shoulder.csv": ("NF34S", 12, 30000),
}


def sweep(field):
    with np.load(field, allow_pickle=False) as data:
        rotor, n, rpm = LOADS[str(data["load_file"])]
        assert bool(data["cyclic"]) and int(data.get("sector_copies", 12)) == n
        assert int(data["rpm"]) == rpm
        xyz, u = data["xyz_mm"], data["displacement_mm"]
        assert xyz.shape == u.shape and xyz.shape[0] == 3
        assert np.isfinite(xyz).all() and np.isfinite(u).all()
        assert data["tets"].shape[0] == 4

    x, y, z = xyz
    r = np.hypot(x, y)
    # Part datum at the vane underside. Pocket bottom is 0.30 mm below it.
    assert np.allclose([r.max(), z.min(), z.max()], [16.55, 0, 5.90], rtol=0, atol=1e-5)
    xp, yp, zp = xyz + u
    rp = np.hypot(xp, yp)
    zp += 0.30
    assert rp.max() < 17 and zp.min() > 0 and zp.max() < 6.60
    return {
        "rotor": rotor,
        "field": field.name,
        "rpm": rpm,
        "sector_nodes": len(r),
        "max_outward_mm": (rp - r).max(),
        "max_axial_up_mm": u[2].max(),
        "radius_at_peak_up_mm": r[u[2].argmax()],
        "radial_gap_mm": 17 - rp.max(),
        "bottom_gap_mm": zp.min(),
        "top_gap_mm": 6.60 - zp.max(),
    }


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions for clearance checks.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("fields", nargs="+", type=Path)
    args = ap.parse_args()
    rows = sorted(map(sweep, args.fields), key=lambda r: r["rotor"])
    with args.output.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
