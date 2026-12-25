"""Use compression-only spacer solutions at the nearest matching axial loads.

The smooth fan load is held constant over a turn. Includes worst-case phase
of the Y-mount rotation, but excludes all production errors, end play and
relative motion of the main plate and the spacer. See installed.py.
"""

import argparse
import csv
import json
from pathlib import Path

from electrical import save
from installed import sweep


def data(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def match(points, thrust, tolerance=5e-5):
    if not points:
        raise ValueError("No spacer loads")
    nearest = min(points, key=lambda f: abs(f - thrust))
    if abs(nearest - thrust) > tolerance:
        raise ValueError(f"No rotor field at {thrust:g} N")
    return points[nearest]


def collect(analysis, files):
    base = analysis / "Structure"
    cases = json.loads((analysis / "cases.json").read_text())
    flow = {r["case"]: r for r in data(analysis / "transient.csv")}
    points = {}
    for f in files:
        field = cases["spin"][f.stem]
        form = cases["structure"][field["source"]]
        tag = Path(form["load"]).stem
        assert field["interference_diametral_um"] == 0
        assert field["modulus_GPa"] == 1 and field["air_scale"] == 1
        assert int(flow[tag]["rpm"]) == field["rpm"]
        load = -float(flow[tag]["axial_N"])
        assert load not in points
        points[load] = (f, tag, form["geometry"])
    rows = []
    by_force = {}
    for file in sorted((base / "Support").glob("C*.csv")):
        for r in data(file):
            force = float(r["thrust_N"])
            if force not in by_force:
                by_force[force] = match(points, force)
            f, tag, geo = by_force[force]
            mount = {
                "front_bond": False,
                "down_mm_N": float(r["pad_drop_mm"]) / force,
                "tilt_rad_N": float(r["tilt_rad"]) / force,
                "pad_deviation_mm_N": float(r["pad_deviation_mm"]) / force,
            }
            (sample,) = sweep(f, geo, {file.stem: mount}, {tag: force}, gaps=(0.30,))
            assert abs(float(r["residual_N"])) < 1e-7
            assert abs(float(r["tilt_rad"]) - sample["tilt_rad"]) < 1e-10
            rows.append({**r, **sample})
    if not rows:
        raise ValueError("Missing Support/C*.csv")
    save(base / "contact_gap.csv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("analysis", type=Path)
    parser.add_argument("fields", type=Path, nargs="+")
    args = parser.parse_args()
    collect(args.analysis, args.fields)
