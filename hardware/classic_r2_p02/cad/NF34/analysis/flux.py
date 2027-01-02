"""Check instantaneous passage balances and the difference between throughflow
and counterflow. Volumetric fluxes apply to incompressible cases only.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from aeroload import values
from evaluate import net_flow
from pack_flow import write
from walls import side


def diagnostics(d):
    cfg = json.loads((d / "conditions.json").read_text())
    assert cfg["split"] and not cfg.get("gas")
    repeat = 1 if cfg.get("annulus") else cfg["n"]
    with np.load(d / "grid.npz") as grid:
        ids = grid["ids"]
        r, z = grid["r"], grid["z"]
    loc = np.argwhere(ids >= 0)
    last = max((p for p in d.glob("0.*") if p.is_dir()), key=lambda p: float(p.name))
    assert np.isclose(float(last.name), cfg["dt"] * cfg["unsteady"], rtol=1e-5)
    poly = d / "constant/polyMesh"
    ne = values(poly / "neighbour", int)
    ow = values(poly / "owner", int)[: len(ne)]
    flux = values(last / "phi") * 60000 * repeat
    assert flux.shape == ne.shape and np.isfinite(flux).all()
    src = loc[ow].T
    dst = loc[ne].T
    height = 0.5 * (z[src[2]] + z[src[2] + 1])
    rows = []

    def add(name, station, phi, target):
        positive = phi[phi > 0].sum()
        negative = -phi[phi < 0].sum()
        rows.append(
            {
                "case": d.name,
                "surface": name,
                "coordinate_mm": station,
                "out_L_min": positive,
                "return_L_min": negative,
                "net_L_min": positive - negative,
                "target_L_min": target,
                "error_L_min": positive - negative - target,
            }
        )

    # Internal radial faces from the eye through the channel. Exclude
    # the supply plenum below the plate, and the motor side of the disc.
    for rad in (7.0, 10.0, 13.0, cfg["R"], cfg["R"] + cfg["inset"]):
        j = int(np.argmin(abs(r - rad)))
        mask = (dst[0] == j) & (src[0] == j - 1) & (height > 0) & (height < cfg["roof"])
        assert mask.any()
        add("channel", r[j], flux[mask], cfg["q"])
    # At the through-hole the positive sign means flow toward the motor.
    j = np.argmin(abs(z))
    axial = (src[2] == j - 1) & (dst[2] == j)
    add("eye", z[j], flux[axial], cfg["q"])
    _, out, ret = net_flow(d, repeat)
    add("ambient", r[-1], np.array([out + ret, -ret]), cfg["q"])
    wall, center, area = side(poly, "stationary")
    pressure = values(last / "p") * 1.2
    rho = np.hypot(center[:, 0], center[:, 1]) * 1000
    base = (abs(center[:, 2] * 1000 + 0.4) < 1e-6) & (rho > 7)
    assert base.sum() > 0
    p = -pressure[wall[base]]
    plenum = np.average(p, weights=np.abs(area[base, 2]))
    entry = (
        -1.2 * np.loadtxt(d / "postProcessing/pressure/0/surfaceFieldValue.dat")[-1, 1]
    )
    return rows, {
        "case": d.name,
        "entry_Pa": entry,
        "underside_mean_Pa": plenum,
        "underside_min_Pa": p.min(),
        "underside_max_Pa": p.max(),
        "bias_pct": 100 * (plenum / entry - 1),
        "R_in_mm": 7.0,
        "R_out_mm": r[-1],
        "solid_floor_gap_mm": cfg["floor"],
    }


def collect(cases, dest):
    rows = []
    pressure = []
    for d in cases:
        f, p = diagnostics(d)
        rows.extend(f)
        pressure.append(p)
    dest.mkdir(exist_ok=True, parents=True)
    write(dest / "internal_flux.csv", rows)
    write(dest / "underside.csv", pressure)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("dest", type=Path)
    ap.add_argument("cases", type=Path, nargs="+")
    args = ap.parse_args()
    collect(args.cases, args.dest)
