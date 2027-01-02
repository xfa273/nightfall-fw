"""Check how much the local floor pressure differs from the underside boundary.

Integrate the last saved field under the 34 mm pocket only. This is a spatial
sensitivity check, not a new estimate of the total adhesion force. Keep both
values at the SAME instant to exclude fluctuations of the imposed-flow field.
"""

import argparse
import csv
import json
from itertools import pairwise
from pathlib import Path

import numpy as np
from aeroload import values


def floor(case):
    c = json.loads((case / "conditions.json").read_text())
    end = c["unsteady"] * c["dt"]
    saved = [d for d in case.glob("0.*") if d.is_dir()]
    last = max(saved, key=lambda d: float(d.name))
    assert np.isclose(float(last.name), end, rtol=1e-5)
    assert (
        "zeroGradient"
        in (last / "p").read_text().split("\n    stationary\n", 1)[1].split("}")[0]
    )
    samples = np.loadtxt(case / "postProcessing/pressure/0/surfaceFieldValue.dat")
    assert np.isclose(samples[-1, 0], end, rtol=1e-5)
    ref = -1.2 * samples[-1, 1]
    with np.load(case / "grid.npz") as grid:
        r = grid["r"]
        th = grid["th"]
        floor_ids = grid["ids"][:, :, 0]
        assert np.isclose(grid["z"][0], -0.4 - c["floor"])
    assert floor_ids.min() >= 0
    p = -1.2 * values(last / "p")[floor_ids]
    # Signed quadrilateral areas from the four corners. The log-spiral mesh
    # bends each angular strip between adjacent radial stations.
    xy = r[:, None] * np.exp(1j * th)
    quad = np.stack((xy[:-1, :-1], xy[1:, :-1], xy[1:, 1:], xy[:-1, 1:]))
    area = 0.5 * np.imag(quad.conj() * np.roll(quad, -1, axis=0)).sum(axis=0)
    assert area.min() > 0
    area *= 1 if c.get("annulus") else c["n"]
    keep = r[1:] < 17.00001
    assert np.isclose(r[1:][keep][-1], 17) and np.isclose(r[0], 0.45)
    a = area[keep]
    assert np.isclose(a.sum(), np.pi * (17**2 - 0.45**2), rtol=0.001)
    local = np.average(p[keep], weights=a)
    diff = (local - ref) * a.sum() / 9806.65
    rows = []
    for i, (lo, hi) in enumerate(pairwise(r)):
        rows.append(
            {
                "case": case.name,
                "time_s": float(last.name),
                "r_min_mm": lo,
                "r_max_mm": hi,
                "area_mm2": area[i].sum(),
                "suction_Pa": np.average(p[i], weights=area[i]),
                "inlet_Pa": ref,
                "within_pocket": int(keep[i]),
            }
        )
    summary = {
        "case": case.name,
        "time_s": float(last.name),
        "boundary_Pa": ref,
        "floor_min_Pa": p[keep].min(),
        "floor_max_Pa": p[keep].max(),
        "pocket_mean_Pa": local,
        "area_mm2": a.sum(),
        "difference_gf": diff,
    }
    return rows, summary


def write(filename, records):
    with filename.open("w", newline="", encoding="utf-8") as stream:
        w = csv.DictWriter(stream, fieldnames=records[0].keys())
        w.writeheader()
        w.writerows(records)


def export(directory, cases):
    profiles, table = [], []
    for case in cases:
        rows, result = floor(case)
        profiles.extend(rows)
        table.append(result)
        print(case.name, "difference in gf", round(result["difference_gf"], 3))
    directory.mkdir(parents=True, exist_ok=True)
    write(directory / "floor-radial.csv", profiles)
    write(directory / "floor-summary.csv", table)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions to validate the integrated area.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("cases", type=Path, nargs="+")
    args = ap.parse_args()
    export(args.output, args.cases)
