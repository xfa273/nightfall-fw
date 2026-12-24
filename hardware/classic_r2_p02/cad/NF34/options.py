"""Connect operating points to vane manufacturing geometry (mm, Pa, L/min).

Use the analytic perimeter of the vane extrusions for the entrance clearance.
No script in this file communicates with hardware.
"""

import argparse
import csv
from collections import defaultdict
from dataclasses import replace
from functools import lru_cache
from math import sqrt
from pathlib import Path

import cadquery as cq

from rotor import build, dimensions, vane

PAIR = (
    ("U34Leak", "U34Head"),
    ("U34H110", "U34H110Flow"),
    ("U34H090", "U34H090Flow"),
    ("U34LeanLow", "U34LeanLowFlow"),
    ("U34Dense", "U34DenseFlow"),
    ("U34DenseLow", "U34DenseLowFlow"),
    ("U34DenseWide", "U34DenseWideFlow"),
)
EXTRA = (
    "U34Shut",
    "U34Flow",
    "U34Fourteen",
    "U34Lean15",
    "U34Lean35",
    "U34Straight",
    "U34DenseFine",
    "U34DenseLaminar",
    "U34Mesh",
    "U34Laminar",
    "U34DenseWideShut",
    "U34DenseWideHigh",
    "U34DenseWideMesh",
    "U34DenseWideLaminar",
    "U34DenseWideShoulder",
    "U34DenseWideLoaded",
    "U34DenseWideAssembled",
)


def rotor_for(row):
    d = dimensions("NF34U")
    assert float(row["shroud_radius_mm"]) == 0 and float(row["gap_mm"]) == d.gap
    assert float(row["tip_radius_mm"]) == d.radius - d.inset
    return replace(
        d,
        n=int(row["vanes"]),
        lean=float(row["lean_deg"]),
        leading=float(row["root_mm"]),
        roof=float(row["roof_mm"]),
    )


@lru_cache
def width(d):
    a = vane(d)
    b = a.rotate((0, 0, 0), (0, 0, 1), 360 / d.n)
    clear = a.distance(b)
    assert clear > 2 * d.foot
    return clear


def results(db, solids=None):
    grouped = defaultdict(list)
    for small, large in PAIR:
        assert rotor_for(db[small]) == rotor_for(db[large])
        for name, q in ((small, 2.5), (large, 10)):
            assert float(db[name]["flow_L_min"]) == q
            grouped[small].append(name)
    for name in EXTRA:
        grouped[name].append(name)
    for key, names in grouped.items():
        d = rotor_for(db[key])
        if solids and key in ("U34Dense", "U34DenseLow", "U34DenseWide", "U34LeanLow"):
            solids.mkdir(parents=True, exist_ok=True)
            part = build(d, 1.03)
            dest = solids / (key + "-Fit.step")
            cq.exporters.export(part, str(dest))
            check = cq.importers.importStep(str(dest)).val()
            assert check.isValid() and len(check.Solids()) == 1
            assert abs(part.Volume() / check.Volume() - 1) < 1e-5
        for name in names:
            row = db[name]
            assert int(row["rpm"]) == 31000
            p = float(row["suction_Pa"])
            q = float(row["flow_L_min"])
            # Hypothetical lossless opening, not a geometrical measurement.
            equiv_mm2 = q / 60000 / sqrt(2 * p / 1.20) * 1e6
            yield {
                "case": name,
                "height_mm": round(d.roof - d.gap, 2),
                "vanes": d.n,
                "lean_deg": d.lean,
                "root_mm": d.leading,
                "minimum_between_unfilleted_vanes_mm": round(width(d), 5),
                "width_minus_two_fillet_radii_mm": round(width(d) - 2 * d.foot, 5),
                "rpm": row["rpm"],
                "flow_L_min": q,
                "suction_Pa": p,
                "force_at_30cm2_gf": round(p * 30 / 98.0665, 2),
                "shaft_mW": row["shaft_mW"],
                "lossless_equivalent_area_mm2": round(equiv_mm2, 4),
            }


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions for geometric validation.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("transient", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument(
        "--solids",
        type=Path,
        help="Optional STEP solids for comparative structural analysis only",
    )
    args = parser.parse_args()
    with args.transient.open(encoding="utf-8-sig") as f:
        table = {r["case"]: r for r in csv.DictReader(f)}
    rows = list(results(table, args.solids))
    with args.report.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
