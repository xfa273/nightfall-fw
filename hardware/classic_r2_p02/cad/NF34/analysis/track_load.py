"""Estimate how a non-uniform pressure at the track affects p*A.

This is a diagnostic of the spatial approximation, not a force calibration.
Take the final CFD track field relative to the simultaneous inlet pressure.
The outer chamber is extended at constant inlet pressure. For the first
0.45 mm use the innermost fluid annulus. The axisymmetric angular mean is
integrated on the actual CAD inset, using the existing flow solution with
a 23 mm radius inlet. No local skirt model or time history of floor p is
implied. Momentum flux in the exhaust and the mechanical skirt force are
not added. Includes a signed area moment about the rotor centre.
"""

import argparse
import csv
import json
from functools import lru_cache
from math import isclose, pi
from pathlib import Path

import numpy as np
from aeroload import values
from electrical import save
from shapely import Point, from_geojson

GRAVITY = 9.80665


def rings(case):
    cfg = json.loads((case / "conditions.json").read_text())
    if (
        not cfg.get("sliding")
        or cfg["case"] != case.name
        or cfg.get("gas")
        or cfg["outer"] != 23
        or cfg["floor"] != 1.2
        or cfg["revs"] < 2
    ):
        raise ValueError(f"Check flow domain for {case}")
    t = np.loadtxt(case / "postProcessing/pressure/0/surfaceFieldValue.dat", ndmin=2)
    last = max(case.glob("0.*/p"), key=lambda p: float(p.parent.name))
    finish = cfg["unsteady"] * cfg["dt"]
    if (
        not isclose(float(last.parent.name), finish, rel_tol=1e-5)
        or not isclose(t[-1, 0], finish, rel_tol=1e-5)
        or len(t) * 5 != cfg["unsteady"]
    ):
        raise ValueError(f"Missing time samples at {case}")
    for patch in ("stationary", "inlet"):
        patch_body = last.read_text().split("\n    " + patch + "\n", 1)[1].split("}")[0]
        if "zeroGradient" not in patch_body:
            raise ValueError("Expected fixed-wall and inlet zeroGradient pressure")
    p = -1.2 * values(last)
    mean = -1.2 * t[-2 * (cfg["spr"] // 5) :, 1].mean()
    instant = -1.2 * t[-1, 1]
    with np.load(case / "grid.npz") as grid:
        r, th, ids, z = (grid[key] for key in ("r", "th", "ids", "z"))
    if (
        ids.max() + 1 != p.size
        or ids[:, :, 0].min() < 0
        or not np.allclose([r[0], r[-1], z[0]], [0.45, 23.0, -1.6])
    ):
        raise ValueError("Missing continuous track underneath the rotor")
    # Mesh chord area gives the angular weights. Use nominal circular
    # radii for moments, to preserve the outline area exactly.
    xy = r[:, None] * np.exp(1j * th)
    quad = np.stack([xy[:-1, :-1], xy[1:, :-1], xy[1:, 1:], xy[:-1, 1:]])
    area = 0.5 * np.imag(quad.conj() * np.roll(quad, -1, axis=0)).sum(axis=0)
    area *= 1 if cfg.get("annulus") else cfg["n"]
    if area.min() <= 0 or not np.isclose(
        area.sum(), pi * (23**2 - 0.45**2), rtol=0.001
    ):
        raise ValueError("Check the bottom surface grid")
    field = p[ids[:, :, 0]]
    shape = np.column_stack(
        (np.average(field, axis=1, weights=area), field.min(axis=1), field.max(axis=1))
    )
    if not np.isfinite(shape).all() or min(mean, instant) <= 0:
        raise ArithmeticError("Invalid pressures")
    return cfg, mean, instant, r, shape - instant


def validate_region(region):
    if (
        region.geom_type != "Polygon"
        or not region.is_valid
        or not region.contains(Point(0, 0))
    ):
        raise ValueError("Use the sealed region containing the intake")


@lru_cache(maxsize=128)
def ring_parts(region, edges):
    validate_region(region)
    radii = np.array(edges, float)
    if radii[0] <= 0 or np.any(np.diff(radii) <= 0) or not np.all(np.isfinite(radii)):
        raise ValueError("Increasing positive radii required")
    focus = Point(0, 0)
    distance = focus.distance(region.boundary)
    rows = []
    for q in radii:
        if q <= distance:
            rows.append((pi * q**2, 0.0, 0.0))
        else:
            poly = region.intersection(focus.buffer(q, quad_segs=512))
            rows.append(
                (poly.area, poly.area * poly.centroid.x, poly.area * poly.centroid.y)
            )
    # Foremost radius here is the OUTER edge of the first fluid annulus.
    # This deliberately covers the unmeshed axis to the first cell.
    parts = np.diff(np.asarray(rows), axis=0, prepend=np.zeros((1, 3)))
    if np.any(parts[:, 0] < -1e-7) or parts[:, 0].sum() > region.area + 1e-7:
        raise ArithmeticError("Clipped annuli do not fit inside the footprint")
    return parts


def integrate(region, r, offset, reference):
    if (
        len(r) < 2
        or not 0 < r[0] < r[1]
        or offset.shape != (len(r) - 1, 3)
        or reference <= 0
        or not np.isfinite(reference)
        or not np.isfinite(offset).all()
        or (offset[:, 0] < offset[:, 1] - 1e-8).any()
        or (offset[:, 2] < offset[:, 0] - 1e-8).any()
    ):
        raise ValueError("Check terminal pressure profile and reference")
    parts = ring_parts(region, tuple(r[1:]))
    areas = parts[:, 0]
    f = reference * region.area
    delta, mx, my = offset[:, 0] @ parts
    if f + delta <= 0:
        raise ArithmeticError("Non-positive pressure load")
    centre = region.centroid
    return {
        "area_cm2": region.area / 100,
        "resolved_cm2": (areas.sum() - pi * r[0] ** 2) / 100,
        "inner_fill_cm2": pi * r[0] ** 2 / 100,
        "extended_cm2": (region.area - areas.sum()) / 100,
        "uniform_gf": f * 1e-3 / GRAVITY,
        "shape_delta_gf": delta * 1e-3 / GRAVITY,
        "estimated_gf": (f + delta) * 1e-3 / GRAVITY,
        "shape_delta_Pa": delta / region.area,
        "delta_pct": 100 * delta / f,
        "angular_min_pct": 100 * (offset[:, 1] @ areas) / f,
        "angular_max_pct": 100 * (offset[:, 2] @ areas) / f,
        "centre_x_mm": (f * centre.x + mx) / (f + delta),
        "centre_y_mm": (f * centre.y + my) / (f + delta),
        "uniform_x_mm": centre.x,
        "uniform_y_mm": centre.y,
    }


def analyze(root, flow, names, dest=None):
    out = dest or root / "Footprint"
    regions = {
        d: from_geojson((root / f"Footprint/inset-{d}mm.json").read_text())
        for d in (1, 1.5, 2, 2.5, 3)
    }
    table = root / "Moving/transient.csv"
    with table.open() as f:
        records = {v["case"]: v for v in csv.DictReader(f)}
    if not names or len(set(names)) != len(names):
        raise ValueError("Supply unique moving-grid case names")
    rows = []
    fields = []
    for name in names:
        row = records[name]
        cfg, mean, instant, r, shape = rings(flow / name)
        if (
            not isclose(mean, float(row["suction_Pa"]), rel_tol=1e-5)
            or float(row["rpm"]) != cfg["rpm"]
            or not isclose(float(row["flow_L_min"]), cfg["q"], abs_tol=1.0e-5)
        ):
            raise ArithmeticError("Check input provenance for " + name)
        h = {
            "case": name,
            "rpm": cfg["rpm"],
            "flow_L_min": cfg["q"],
            "mean_inlet_Pa": mean,
            "terminal_inlet_Pa": instant,
            "terminal_time_s": cfg["unsteady"] * cfg["dt"],
        }
        for i, (avg, lo, hi) in enumerate(shape):
            fields.append(
                {
                    **h,
                    "r_inner_mm": r[i],
                    "r_outer_mm": r[i + 1],
                    "delta_Pa": avg,
                    "min_delta_Pa": lo,
                    "max_delta_Pa": hi,
                }
            )
        for inset, region in regions.items():
            rows.append({**h, "inset_mm": inset, **integrate(region, r, shape, mean)})
    save(out / "track_profile.csv", fields)
    save(out / "track_load.csv", rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="Analysis directory")
    parser.add_argument(
        "flow", type=Path, help="Location of moving cases with terminal pressure fields"
    )
    parser.add_argument("names", nargs="+")
    parser.add_argument("--dest", type=Path)
    analyze(**vars(parser.parse_args()))
