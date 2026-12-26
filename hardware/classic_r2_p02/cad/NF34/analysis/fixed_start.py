"""Common-command screen for winding-RMS-limited acceleration.

Use measured-in-CAD polar inertia and separate moving-mesh load curves.
Every winding scenario receives the same timer settings, final command
and slew time. The tabulation is for model comparison, never for upload.
"""

import argparse
import csv
from dataclasses import replace
from itertools import groupby, product
from math import isclose, sqrt
from pathlib import Path

from carrier import CARRIERS
from electrical import AREA, LIMIT, save
from operating import Air, Curve
from slew import evaluate
from winding import Motor

TIMES = (1200, 2400, 4800)
WIDE = (50000, 100000, 200000)


def settings(hz):
    """Nominal case first. Additional cases are joint voltage/L sensitivity."""
    m = Motor()
    yield m
    if hz in WIDE:
        for v, L in product((10.5, 11.1, 12.6), (5.0, 20.0)):
            if v != m.bus_V or L != m.inductance_uH:
                yield replace(m, bus_V=v, inductance_uH=L)


def by_command(sets):
    """Yield aligned commands; never impute missing pressure or speed."""
    if not sets:
        raise ValueError("Missing ramp data")
    maps = []
    reference = None
    for rows in sets:
        vs = {}
        for r in rows:
            meta = tuple(r[k] for k in ("hz", "J_kg_m2", "full_ms"))
            if reference is None:
                reference = meta
            elif reference != meta:
                raise ValueError("Mix of speeds, inertia or update schedules")
            command = r["requested_pct"]
            if command in vs:
                raise ValueError("Repeated command")
            vs[command] = r
        maps.append(vs)
    for command in sorted(set.intersection(*(set(d) for d in maps))):
        band = [d[command] for d in maps]
        if len({r["actual_duty"] for r in band}) != 1:
            raise ValueError("Inconsistent timer quantization")
        if all(r["steady_Pa"] is not None for r in band):
            yield band


def metrics(band):
    """Guaranteed only across the listed scenarios, with the stated model."""
    ref = band[0]
    limiting = max(band, key=lambda r: r["max_bound_A"])
    pressure = min(band, key=lambda r: r["steady_Pa"])
    return {
        "requested_pct": ref["requested_pct"],
        "actual_duty": ref["actual_duty"],
        "time_to_final_command_ms": ref["time_to_final_command_ms"],
        "min_Pa": pressure["steady_Pa"],
        "nominal_Pa": ref["steady_Pa"],
        "max_Pa": max(r["steady_Pa"] for r in band),
        "max_rpm": max(r["steady_rpm"] for r in band),
        "nominal_period_bound_A": ref["max_bound_A"],
        "max_period_bound_A": limiting["max_bound_A"],
        "max_steady_A": max(r["steady_rms_A"] for r in band),
        "max_steady_copper_W": max(r["steady_copper_W"] for r in band),
        "max_current_V": limiting["V"],
        "max_current_L_uH": limiting["L_uH"],
        "min_pressure_V": pressure["V"],
        "min_pressure_L_uH": pressure["L_uH"],
    }


def scan(sets, stress, limit=LIMIT):
    """Compare the same command over all cases, including the startup RMS."""
    if not (stress > 0 and limit > 0):
        raise ValueError("Positive comparison thresholds required")
    rows = [metrics(band) for band in by_command(sets)]
    keys = tuple(metrics([sets[0][0]]))
    for name, speed in (
        ("electrical", None),
        ("fixed50k", 50000.0),
        ("scaled10MPa", 54000.0 * sqrt(10 / stress)),
    ):
        scope = [r for r in rows if speed is None or r["max_rpm"] <= speed]
        usable = [r for r in scope if r["max_period_bound_A"] <= limit]
        best = max(usable, key=lambda r: r["min_Pa"], default=None)
        yield {
            "screen": name,
            "rpm_cap": speed,
            "ceiling_rms_A": limit,
            "settings": len(sets),
            "valid_commands": len(usable),
            **(best if best else {k: None for k in keys}),
        }


def inputs(folder):
    """Read exactly the mapped rows used by the ideal response comparison."""
    with (folder / "Moving/Families/rotor_curves.csv").open() as f:
        rows = sorted(csv.DictReader(f), key=lambda r: r["geometry"])
    with (folder / "Structure/finite_rotation.csv").open() as f:
        mechanics = {r["case"]: float(r["peak_MPa"]) for r in csv.DictReader(f)}
    for name, group in groupby(rows, key=lambda r: r["geometry"]):
        items = list(group)
        model = Curve(
            [
                Air(*(float(r[k]) for k in ("rpm", "q", "pa", "torque", "thrust")))
                for r in items
            ],
            AREA,
        )
        j = float(items[0]["rotor_J_kgm2"])
        if j <= 0 or any(
            float(r["CdA_mm2"]) != AREA
            or float(r["rotor_J_kgm2"]) != j
            or float(r["map_top_rpm"]) != max(model.speeds)
            for r in items
        ):
            raise ValueError("Inconsistent rotor model")
        if min(model.speeds) != 18000 or max(model.speeds) < 73000:
            raise ValueError("Too few rotor speeds")
        stress = mechanics[f"NLAN{name}R54h102n540"]
        yield name, model, j, stress


def crosscheck(folder, curve, J, hz, full, rows):
    """The shortcut for the primary fan is a consistency check, not a source."""
    path = folder / "Moving/Electrical/slew_grid.csv"
    if not path.exists():
        return
    with path.open() as f:
        other = [
            r
            for r in csv.DictReader(f)
            if (float(r["V"]), float(r["L_uH"]), float(r["hz"]), int(r["full_ms"]))
            == (11.1, 20, hz, full)
        ]
    if curve.area != AREA or not other or float(other[0]["J_kg_m2"]) != J:
        raise ValueError("Mismatched primary rotor")
    for a, b in zip(other, rows, strict=True):
        for k in ("requested_pct", "max_bound_A", "steady_rpm", "steady_rms_A"):
            if not isclose(float(a[k]), b[k], rel_tol=1e-8, abs_tol=1e-9):
                raise ValueError(f"Inconsistent primary results for {k}")


def study(folder, codes=()):
    results = []
    records = []
    for name, curve, inertia, stress in inputs(folder):
        if codes and name not in codes:
            continue
        print(name, round(inertia * 1e9, 3), flush=True)
        for hz, full in product(CARRIERS, TIMES):
            sets = [list(evaluate(curve, m, hz, inertia, full)) for m in settings(hz)]
            if name == "C140":
                crosscheck(folder, curve, inertia, hz, full, sets[0])
            if any(not values for values in sets):
                raise ValueError("Empty ramp grid")
            for rows in sets:
                for r in rows:
                    if r["max_bound_A"] < r["steady_rms_A"] - 1e-8:
                        raise ValueError("Ramp peak below steady RMS")
                    records.append({"geometry": name, **r})
            for group in [sets[:1], sets] if len(sets) > 1 else [sets]:
                for data in scan(group, stress):
                    results.append(
                        {"geometry": name, "hz": hz, "full_ms": full, **data}
                    )
    if not results or (codes and {r["geometry"] for r in results} != set(codes)):
        raise ValueError("Missing comparison data")
    out = folder / "Moving/Families"
    save(out / "fixed_start.csv", results)
    save(out / "fixed_grid.csv", records)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("codes", nargs="*")
    study(**vars(p.parse_args()))
