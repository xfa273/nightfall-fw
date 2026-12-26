"""Transfer rotor and mount deflections to the NF34 clearance and flow models.

Lengths in mm. The solid solver clamps the shaft and uses the lowest blade
face as z=0. Here the still platform is z=0 and the mounting face z=7.6.
"""

import argparse
import json
from math import cos, sin
from pathlib import Path

import numpy as np


def deformed(
    field, geometry, support, thrust_N, rpm=None, gap=0.30, *, clearance_only=False
):
    """Return fluid mesh overrides and external clearance bounds.

    Scaling a reference field by n² assumes an unchanged pressure coefficient.
    The final design also uses its directly computed aerodynamic load field.
    The pressure solver includes mean settlement but not azimuthal tilt.
    """
    if thrust_N < 0:
        raise ValueError("Use a positive downward thrust magnitude")
    with np.load(field, allow_pickle=False) as f:
        if not bool(f["cyclic"]) or f["sector_copies"] != geometry["n"]:
            raise ValueError("Wrong cyclic sector")
        rpm0 = float(f["rpm"])
        factor = (rpm / rpm0) ** 2 if rpm is not None else 1.0
        x, y, z = f["xyz_mm"]
        ux, uy, uz = f["displacement_mm"] * factor
        stress = f["principal_MPa"] * factor
        tets = f["tets"]
    r = np.hypot(x, y)
    ur = (x * ux + y * uy) / r
    tip = geometry["R"]
    radius = tip + geometry.get("inset", 0.28)
    height = geometry["roof"] - geometry["gap"]
    disc = geometry["disc_thickness"]
    assert np.allclose([r.max(), z.min(), z.max()], [radius, 0, 5.9], atol=2e-5)
    assert not geometry["shroud"]
    rows = [[2.1, 0.0, 0.0, 0.0]]
    radii = [
        3.5,
        geometry["root"],
        5.0,
        6.0,
        7.0,
        *np.arange(8.0, tip - 0.38, 1.0),
        tip,
        radius,
    ]
    for radius_i in sorted(set(radii)):
        sel = abs(r - radius_i) < (0.015 if radius_i == radius else 0.13)
        low = sel & (z < 0.17)
        high = sel & (z >= height - 0.015) & (z <= height + disc + 0.015)
        if not high.any():
            high = sel & (z >= height - 0.015)
        assert high.any()
        if not low.any():
            low = high
        rows.append(
            [
                radius_i,
                (uz[low].mean() + uz[high].mean()) / 2,
                ur[low].mean(),
                ur[high].mean(),
            ]
        )
    curve = np.round(rows, 6).tolist()
    drop = thrust_N * support["down_mm_N"]
    tilt = thrust_N * support["tilt_rad_N"]
    effective = gap - drop
    if not clearance_only and not 0 < effective < 0.5:
        raise ValueError("Invalid inlet gap for CFD")
    # Tilt in the most adverse direction for each vertex, for all rotor phases.
    # Linear tetrahedra are contained within these convex cylinder bounds.
    rp = np.hypot(x + ux, y + uy)
    lever = 7.6 - (z + uz + gap)
    zc = 7.6 - drop - lever * cos(tilt)
    min_z = zc - rp * sin(tilt)
    max_z = zc + rp * sin(tilt)
    radial = rp + abs(lever) * sin(tilt)
    active = np.all(r[tets] > 2.10, axis=0)
    metrics = {
        "rpm": rpm if rpm is not None else rpm0,
        "down_N": thrust_N,
        "mount_drop_mm": drop,
        "tilt_rad": tilt,
        "max_up_mm": uz.max(),
        "max_out_mm": ur.max(),
        "side_mm": 17.0 - radial.max(),
        "floor_mm": min_z.min(),
        "top_nominal_plane_mm": 6.6 - max_z.max(),
        "stress_MPa": stress.max(),
        "outer_stress_MPa": stress[active].max(),
        "p999_MPa": np.percentile(stress, 99.9),
    }
    if clearance_only:
        return None, metrics
    return {
        "gap": round(effective, 6),
        "roof": round(effective + height, 6),
        "hub_top": round(effective + 5.90, 6),
        "rise": curve[-1][1],
        "deflection": curve,
    }, metrics


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("field", type=Path)
    p.add_argument("geometry", type=Path)
    p.add_argument("support", type=Path)
    p.add_argument("thrust_N", type=float)
    p.add_argument("--rpm", type=float)
    p.add_argument("--gap", type=float, default=0.3)
    args = vars(p.parse_args())
    for key in ("geometry", "support"):
        args[key] = json.loads(args[key].read_text())
    overrides, metrics = deformed(**args)
    print(json.dumps({"flow": overrides, "clearance": metrics}, indent=2))
