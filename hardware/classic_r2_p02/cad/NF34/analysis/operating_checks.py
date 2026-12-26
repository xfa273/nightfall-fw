"""Independent W011 operating points, with one update from the pressure load.

The additional cases use the mapped speed and flow as prescribed inputs.
They never enter the map or the candidate ranking. Re-evaluate the leakage
residual, copper loss and thrust after transferring one more sampled turn
to two solid grids and feeding the 75 micrometre displacement back to CFD.
"""

import argparse
import csv
import json
from dataclasses import replace
from math import isclose, pi
from pathlib import Path

from electrical import AREA, HZ, LIMIT, REFERENCE_PA, save
from operating import Air, flow, force_gf
from ranking import make_curve, moving_table, samples
from selection import read
from winding import Motor, at_speed

TARGETS = {"Lift": (32971, 32), "Heat": (49866, 50), "Bound": (56502, 54)}
CARRIERS = (HZ[0], 20000, 50000, 100000, 200000)


def drive(point, hz):
    m = Motor()
    wave = at_speed(m, hz, point.rpm, point.torque)
    if wave is None or abs(wave.power_balance(m, point.rpm)) > 1e-8:
        raise ValueError("Cannot balance this winding at the requested steady speed")
    power = wave.report(m, point.rpm)
    if not isclose(
        power["shaft_W"], point.torque * point.rpm * pi / 30000, abs_tol=1e-7
    ):
        raise ArithmeticError("Shaft power mismatch")
    return {
        "hz": hz,
        **{
            k: power[k]
            for k in (
                "duty",
                "mean_A",
                "rms_A",
                "peak_A",
                "source_A",
                "copper_W",
                "bus_W",
                "shaft_W",
            )
        },
        "within_steady_095": wave.rms_A <= LIMIT,
    }


def compare(mapped, direct):
    if not (
        mapped.rpm == direct.rpm
        and isclose(mapped.q, direct.q, rel_tol=0, abs_tol=5.1e-8)
    ):
        raise ValueError("Different prescribed speed or inlet flow")
    if not (
        mapped.q > 0
        and min(
            mapped.pa,
            direct.pa,
            mapped.torque,
            direct.torque,
            mapped.thrust,
            direct.thrust,
        )
        > 0
        and isclose(flow(AREA, mapped.pa), mapped.q, abs_tol=1e-8)
    ):
        raise ValueError("Check nominal leakage, pressure and force signs")
    return {
        "rpm": direct.rpm,
        "specified_L_min": direct.q,
        "mapped_Pa": mapped.pa,
        "mapped_mNm": mapped.torque,
        "mapped_N": mapped.thrust,
        "direct_Pa": direct.pa,
        "direct_mNm": direct.torque,
        "direct_N": direct.thrust,
        "direct_gf_30cm2": force_gf(direct.pa),
        "delta_Pa_pct": 100 * (direct.pa / mapped.pa - 1),
        "delta_mNm_pct": 100 * (direct.torque / mapped.torque - 1),
        "delta_N_pct": 100 * (direct.thrust / mapped.thrust - 1),
        "leak_minus_specified_L_min": flow(AREA, direct.pa) - direct.q,
        "equivalent_CdA_mm2": direct.q / flow(1, direct.pa),
    }


def records(file):
    with file.open(encoding="utf-8-sig") as f:
        yield from csv.DictReader(f)


def manifest(folder, curves):
    """Validate correspondence with the published map at rounded target speeds."""
    full = [
        r
        for r in records(folder / "loaded_drive.csv")
        if r["geometry"] == "W011"
        and r["screen"] == "br07_10_both"
        and float(r["hz"]) == 100000
        and float(r["extra_mm"]) == 0
    ]
    if (
        len(full) != 1
        or float(full[0]["ceiling_A"]) != LIMIT
        or float(full[0]["CdA_mm2"]) != AREA
    ):
        raise ValueError("Missing or inconsistent operating limit")
    actual = (
        curves.speed_at(REFERENCE_PA),
        curves.speed_at(3000),
        float(full[0]["rpm"]),
    )
    if [round(n) for n in actual] != [t[0] for t in TARGETS.values()]:
        raise ValueError("Operating points belong to a different map or screen")


def verify_transfer(root, out, index, label, bracket):
    rpm, _ = TARGETS[label]
    first = f"WP{label}A"
    return transfer(root, out, index, rpm, first, 0.30, bracket)


def transfer(root, out, index, rpm, first, assembly_gap, bracket):
    """Verify one independently sampled turn against both FE meshes."""
    source = "D" + first
    load = "Avg" + source + ".csv"
    average = read(out / "axial.csv")[source]
    pressure = -float(average["pressure_force_N"])
    thrust = pressure - float(average["viscous_force_N"])
    rings = list(records(out / source / "load.csv"))
    copied = list(records(root / "Structure/Loads" / load))
    if not (
        len(copied) == len(rings) > 0
        and all(
            set(i) == set(j) and all(float(i[k]) == float(j[k]) for k in i)
            for i, j in zip(copied, rings, strict=True)
        )
        and isclose(-sum(float(r["axial_N"]) for r in rings), pressure, abs_tol=1e-7)
    ):
        raise ValueError("Missing or non-conservative sampled pressure load")
    support = [r for r in records(out / "support.csv") if r["load_case"] == first]
    if len(support) != 2:
        raise ValueError("Two structural grids required")
    rows = []
    solid = read(root / "Structure/finite_rotation.csv")
    for mesh in (102, 75):
        key = f"AAvg{source}h{mesh}"
        field = f"NL{key}n{rpm // 100}"
        info = solid[field]
        structure = index["structure"][key]
        row = next(r for r in support if r["field"] == field)
        if not (
            info["source"] == key
            and structure["load"] == load
            and isclose(structure["h"], mesh * 0.001)
            and structure["rpm"] == rpm == float(info["rpm"]) == float(row["rpm"])
            and row["support"] == "br07"
            and row["front_bond"] == "True"
            and float(row["build_gap_mm"]) == assembly_gap
            and structure.get("build_gap_mm", 0.30) == assembly_gap
            and float(info["interference_diametral_um"]) == 0
            and float(info["modulus_GPa"]) == float(info["air_scale"]) == 1
            and isclose(float(info["load_N"]), pressure, abs_tol=1e-6)
            and isclose(float(row["down_N"]), thrust, abs_tol=1e-6)
            and isclose(float(info["peak_MPa"]), float(row["stress_MPa"]), abs_tol=1e-7)
            and isclose(
                float(row["mount_drop_mm"]), thrust * bracket["down_mm_N"], abs_tol=1e-7
            )
        ):
            raise ValueError("Inconsistent pressure, spin or support data for " + field)
        gap = min(float(row[k]) for k in ("side_mm", "floor_mm", "top_to_pad_mm"))
        rows.append(
            {
                "case": source,
                "field": field,
                "rpm": rpm,
                "mesh_um": mesh,
                "pressure_load_N": pressure,
                "thrust_N": thrust,
                "stress_MPa": float(info["peak_MPa"]),
                "min_gap_mm": gap,
                "stress_le_10_and_gap_ge_010": float(info["peak_MPa"]) <= 10
                and gap >= 0.1,
            }
        )
    return rows


def study(root):
    moving = root / "Moving"
    out = moving / "OperatingPoints"
    table = moving_table(root)
    curve = make_curve(samples(table, "W011"), AREA)
    manifest(moving / "Families", curve)
    index = json.loads((root / "cases.json").read_text())
    bracket = json.loads((root / "Structure/Support/br07.json").read_text())
    matched = []
    checks = []
    currents = []
    for label, (rpm, node) in TARGETS.items():
        mapped = curve(rpm)
        transferred = verify_transfer(root, out, index, label, bracket)
        checks += transferred
        runs = {"A": 0.30, "B": 0.30}
        if label == "Heat":
            runs.update(G25=0.25, G35=0.35)
        for stage, gap in runs.items():
            name = f"WP{label}" + stage
            s = index["flow"][name]
            row = table[name]
            air = Air.from_csv(row)
            field = (
                f"NLANW011R{node}h75n{10 * node}"
                if stage == "A"
                else transferred[-1]["field"]
            )
            force = mapped.thrust if stage == "A" else transferred[-1]["thrust_N"]
            if not (
                row["case"] == "D" + name
                and s["field"] == field
                and s["nominal_key"] == "W011"
                and s["assembly_gap"] == gap
                and s["scale"] == 0.855
                and s["spr"] == 1050
                and s["revs"] == 5
                and s["rpm"] == rpm
                and float(format(s["q"], ".7g")) == air.q
                and isclose(s["support_load"], force, abs_tol=1e-7)
                and isclose(
                    s["gap"], gap - bracket["down_mm_N"] * force, abs_tol=5.1e-7
                )
            ):
                raise ValueError(
                    "Wrong displacement field, gap, tilt or thrust for " + name
                )
            # The transient summary rounds physical quantities to seven significant digits.
            # Use the unrounded prescribed flow after checking the summary above.
            air = replace(air, q=s["q"])
            detail = compare(mapped, air)
            matched.append(
                dict(
                    case=row["case"],
                    point=label,
                    stage=stage,
                    build_gap_mm=gap,
                    effective_gap_mm=s["gap"],
                    rise_mm=s["rise"],
                    field=field,
                    **detail,
                )
            )
            for hz in CARRIERS:
                baseline = drive(mapped, hz)
                direct = drive(air, hz)
                currents.append(
                    dict(
                        case=row["case"],
                        point=label,
                        stage=stage,
                        rpm=rpm,
                        baseline_rms_A=baseline["rms_A"],
                        baseline_copper_W=baseline["copper_W"],
                        **direct,
                    )
                )
    save(out / "flow_check.csv", matched)
    save(out / "current_check.csv", currents)
    save(out / "stress_check.csv", checks)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    study(**vars(parser.parse_args()))
