"""Compare clamped-bore sensitivity at matched W011 pressure loads.

Prescribe outward radial displacement to the clamped shaft region. The
imposed diametral expansion is not derived from nominal print tolerance.
It does not model insertion, separation, slip, creep or yielding. Elastic
results above the material's range serve only as warnings. The simplified
thick cylinder neglects centrifugal and pressure loads at every speed.
"""

import argparse
import json
from collections import defaultdict
from math import isclose, isfinite
from pathlib import Path

from contact_gap import data
from electrical import save
from installed import hub_estimate
from spacer import POINTS, ROTOR

STATIONS = ("DWPHeatA", "DWP55Gap30B", "DWP55Gap25B")


def plan(k):
    """(rotor speed, diametral displacement in micrometres, E in GPa)."""
    if k not in STATIONS:
        raise ValueError("Unknown W011 load")
    rpm = POINTS[k][0]
    for fit in (0, 2, 5, 10, 30):
        yield rpm, fit, 1.0
    if rpm == 55000:
        for fit in (5, 30):
            yield 0, fit, 1.0
        for e in (0.75, 1.30):
            yield rpm, 0, e
            if k == "DWP55Gap30B":
                yield rpm, 5, e


def pathkey(k, h, rpm, fit, e):
    name = f"NLAAvg{k}h{h}n{rpm // 100}"
    if fit:
        name += f"fit{fit}"
    if e != 1:
        name += f"E{round(e * 100)}"
    return name


def check(k, h, condition, r, index, reference):
    rpm, fit, e = condition
    name = pathkey(k, h, rpm, fit, e)
    nm = f"AAvg{k}h{h}"
    cfg = index["spin"][name]
    source = index["structure"][nm]
    gap = POINTS[k][1]
    scale = 1 if rpm else 0
    if not (
        cfg["source"] == nm == r["source"]
        and cfg["interference_diametral_um"]
        == fit
        == float(r["interference_diametral_um"])
        and cfg["air_scale"] == scale == float(r["air_scale"])
        and cfg["modulus_GPa"] == e == float(r["modulus_GPa"])
        and cfg["rpm"] == rpm == float(r["rpm"])
        and source["geometry"]["n"] == 14 == int(r["vanes"])
        and source["h"] == h / 1000
        and source["load"] == f"Avg{k}.csv"
        and source.get("build_gap_mm", 0.30) == gap
        and float(r["residual_N"]) < 1.0e-6
        and isclose(
            float(r["load_N"]),
            float(reference["pressure_load_N"]) * scale,
            abs_tol=1.0e-7,
        )
    ):
        raise ValueError(f"Unmatched pressure or engagement in {name}")
    peak = float(r["peak_MPa"])
    if not (
        peak >= float(r["peak_hub_MPa"]) > 0
        and peak >= float(r["peak_outer_MPa"]) > 0
        and isfinite(peak)
        and (
            fit
            or e != 1
            or isclose(peak, float(reference["stress_MPa"]), abs_tol=1.0e-8)
        )
    ):
        raise ValueError(f"Inconsistent principal stress in {name}")
    return {
        "field": name,
        "case": k,
        "mesh_um": h,
        "build_gap_mm": gap,
        "rpm": rpm,
        "E_GPa": e,
        "interference_um": fit,
        "pressure_load_N": float(r["load_N"]),
        "cylinder_at_rest_MPa": hub_estimate(fit, e)["elastic_hoop_MPa"],
        "stress_MPa": peak,
        "hub_MPa": float(r["peak_hub_MPa"]),
        "outer_MPa": float(r["peak_outer_MPa"]),
        "peak_radius_mm": float(r["peak_r_mm"]),
        "up_mm": float(r["max_up_mm"]),
        "growth_mm": float(r["radius_growth_mm"]),
        "tets": int(r["tets"]),
        "residual_N": float(r["residual_N"]),
    }


def summary(rows):
    pairs = defaultdict(dict)
    for r in rows:
        key = (r["case"], r["rpm"], r["interference_um"], r["E_GPa"])
        h = r["mesh_um"]
        if h in pairs[key]:
            raise ValueError("Duplicate mesh")
        pairs[key][h] = r
    for (k, n, fit, e), a in pairs.items():
        if set(a) != set(ROTOR):
            raise ValueError("A pair of structure grids is required")
        peak = max(r["stress_MPa"] for r in a.values())
        yield {
            "case": k,
            "build_gap_mm": POINTS[k][1],
            "rpm": n,
            "E_GPa": e,
            "interference_um": fit,
            "cylinder_at_rest_MPa": a[75]["cylinder_at_rest_MPa"],
            "peak_102_MPa": a[102]["stress_MPa"],
            "peak_075_MPa": a[75]["stress_MPa"],
            "max_hub_MPa": max(r["hub_MPa"] for r in a.values()),
            "max_outer_MPa": max(r["outer_MPa"] for r in a.values()),
            "max_up_mm": max(r["up_mm"] for r in a.values()),
            "max_growth_mm": max(r["growth_mm"] for r in a.values()),
            "peak_above_comparison_10_MPa": peak > 10,
            "peak_above_reference_20_MPa": peak > 20,
        }


def study(root):
    index = json.loads((root / "cases.json").read_text())
    f = root / "Moving"
    direct = f / "Placement"
    reference = data(f / "OperatingPoints/stress_check.csv") + data(
        direct / "stress.csv"
    )
    ref = {(r["case"], int(r["mesh_um"])): r for r in reference}
    cases = data(root / "Structure/finite_rotation.csv")
    values = {r["case"]: r for r in cases}
    if len(values) != len(cases) or len(ref) != len(reference):
        raise ValueError("Duplicated reference or finite-rotation case")
    rows = []
    for k in STATIONS:
        for cond in plan(k):
            for h in ROTOR:
                name = pathkey(k, h, *cond)
                rows.append(check(k, h, cond, values[name], index, ref[k, h]))
    summed = list(summary(rows))
    save(direct / "fit_detail.csv", rows)
    save(direct / "fit.csv", summed)
    print(len(rows), "expansion and stiffness cases", len(summed), "pairs")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    study(**vars(ap.parse_args()))
