"""Mounted W011 at 55,000 rpm and a reduced floor gap at 49,866 rpm.

Start with the leakage flow from the standard-height performance map.
Use each additional turn to update the shaft engagement, pressure load
and deformed geometry. For pass B also update the leakage flow using
the pass A pressure. Report the residual instead of assuming equilibrium.
Never fit these validation data into the original map.
"""

import argparse
import json
from dataclasses import replace
from itertools import product
from math import isclose
from pathlib import Path

from axial_drag import EFFECTIVE_MM
from electrical import AREA, save
from operating import Air, flow, force_gf
from operating_checks import CARRIERS, drive, records, transfer
from ranking import make_curve, moving_table, samples
from supply import BATT
from tolerance import INDUCTANCE
from torque_margin import local
from winding import Motor

CHECKS = (
    (49866, 0.25, "WPHeatG25", "WPHeatG25B"),
    (55000, 0.30, "WP55Gap30A", "WP55Gap30B"),
    (55000, 0.25, "WP55Gap25A", "WP55Gap25B"),
)


def require_case(row, spec, name, rpm, gap, bracket, field, force, demand):
    """Prescribed flow retains more precision than the published flow summary."""
    point = Air.from_csv(row)
    if not (
        row["case"] == "D" + name
        and spec["field"] == field
        and spec["nominal_key"] == "W011"
        and spec["assembly_gap"] == gap
        and spec["scale"] == 0.855
        and spec["spr"] == 1050
        and spec["revs"] == 5
        and spec["rpm"] == rpm == point.rpm
        and float(format(spec["q"], ".7g")) == point.q
        and isclose(spec["q"], demand, rel_tol=0, abs_tol=1e-6)
        and isclose(spec["support_load"], force, abs_tol=1e-7)
        and isclose(spec["gap"], gap - bracket["down_mm_N"] * force, abs_tol=5.1e-7)
        and min(point.pa, point.q, point.torque, point.thrust) > 0
    ):
        raise ValueError("Mismatched pressure, displacement or flow for " + name)
    return replace(point, q=spec["q"])


def summary(p, ref, gap, meshes):
    if (
        p.rpm != ref.rpm
        or len(meshes) != 2
        or {r["mesh_um"] for r in meshes} != {75, 102}
        or any(r["rpm"] != p.rpm for r in meshes)
        or not 0 < gap < 0.70
    ):
        raise ValueError("Check matched speeds, build gap, and both FE grids")
    required = flow(AREA, p.pa)
    return {
        "rpm": p.rpm,
        "build_gap_mm": gap,
        "pad_gap_mm": round(0.70 - gap, 3),
        "shaft_engaged_mm": round(2.30 + gap, 3),
        "straight_mm": round(2.12 + gap, 3),
        "specified_L_min": p.q,
        "pressure_Pa": p.pa,
        "force_30cm2_gf": force_gf(p.pa),
        "torque_mNm": p.torque,
        "thrust_N": p.thrust,
        "leak_minus_specified_L_min": required - p.q,
        "leakage_error_pct": 100 * (required / p.q - 1),
        "equivalent_CdA_mm2": p.q / flow(1, p.pa),
        "delta_Pa_pct": 100 * (p.pa / ref.pa - 1),
        "delta_mNm_pct": 100 * (p.torque / ref.torque - 1),
        "worst_peak_MPa": max(r["stress_MPa"] for r in meshes),
        "min_gap_mm": min(r["min_gap_mm"] for r in meshes),
        "both_meshes_pass": all(r["stress_le_10_and_gap_ge_010"] for r in meshes),
    }


def powered(p):
    for hz in CARRIERS:
        nominal = drive(p, hz)
        for v, L, c in product(BATT, INDUCTANCE, EFFECTIVE_MM):
            m = replace(Motor(), bus_V=v, inductance_uH=L)
            data = local(m, hz, p.rpm, p.torque, p.thrust, c)
            if m == Motor() and c == 0:
                for key in ("duty", "rms_A", "mean_A", "peak_A", "copper_W"):
                    if not isclose(nominal[key], data[key], abs_tol=1e-7):
                        raise ArithmeticError(
                            "Mismatch between nominal and local loads"
                        )
            yield data


def study(root):
    moving = root / "Moving"
    out = moving / "Placement"
    table = moving_table(root)
    curve = make_curve(samples(table, "W011"), AREA)
    index = json.loads((root / "cases.json").read_text())
    bracket = json.loads((root / "Structure/Support/br07.json").read_text())
    earlier = next(
        r
        for r in records(moving / "OperatingPoints/stress_check.csv")
        if r["case"] == "DWPHeatA" and int(r["mesh_um"]) == 75
    )
    cases = []
    stress = []
    currents = []
    for rpm, gap, a, b in CHECKS:
        ref = curve(rpm)
        demand = ref.q
        if rpm == 49866:
            field = earlier["field"]
            force = float(earlier["thrust_N"])
        else:
            field = "NLANW011R54h75n540"
            force = ref.thrust
        for stage, name in (("A", a), ("B", b)):
            s = index["flow"][name]
            point = require_case(
                table[name], s, name, rpm, gap, bracket, field, force, demand
            )
            meshes = transfer(root, out, index, rpm, name, gap, bracket)
            stress.extend(meshes)
            info = summary(point, ref, gap, meshes)
            keys = {"case": "D" + name, "stage": stage}
            cases.append(
                dict(
                    **keys,
                    source_field=field,
                    source_N=force,
                    effective_gap_mm=s["gap"],
                    rise_mm=s["rise"],
                    reference="standard_map" if stage == "A" else "pass_A",
                    **info,
                )
            )
            for data in powered(point):
                currents.append(
                    dict(
                        **keys, rpm=rpm, build_gap_mm=gap, pressure_Pa=point.pa, **data
                    )
                )
            ref = point
            demand = flow(AREA, point.pa)
            field = meshes[-1]["field"]
            force = meshes[-1]["thrust_N"]
    save(out / "direct.csv", cases)
    save(out / "loads.csv", currents)
    save(out / "stress.csv", stress)
    print(
        len(cases),
        "loads,",
        len(currents),
        "motor conditions,",
        len(stress),
        "structural checks",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    study(**vars(parser.parse_args()))
