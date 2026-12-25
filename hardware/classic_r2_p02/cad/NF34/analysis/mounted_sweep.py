"""Compare mounted warpage and winding-limited suction with updated rotor loads.

Use the same structural mesh setting and bracket idealizations across rotors.
The optional 0.075 mm series uses separate files from the 0.102 mm baseline.
Use seven finite-rotation solutions per rotor, rather than rescaling one peak.
Mechanical loading is from the specified Q/n MRF runs. Operating points are
independently computed from moving-grid CFD and the nominal skirt law.
"""

import argparse
import json
from itertools import product
from math import isclose
from pathlib import Path

from contact_gap import data
from electrical import AREA, HZ, LIMIT, save
from envelope import Support
from installed import sweep
from operating import best, steady
from ranking import make_curve, moving_table, samples
from selection import read
from winding import Motor

RPM_K = (32, 43, 50, 54, 60, 67, 73)
BRACKETS = ("br07", "br04")
FREQUENCIES = (HZ[0], 50000, 100000, 200000)


def nodal_rows(root, codes, field_dir, mesh_um=102):
    if mesh_um not in (75, 102):
        raise ValueError("Expected a matched 75 or 102 micrometre mesh")
    config = json.loads((root / "cases.json").read_text())
    structures = config["structure"]
    fields = read(root / "Structure/finite_rotation.csv")
    mrf = read(root / "transient.csv")
    supports = {
        k: json.loads((root / "Structure/Support" / (k + ".json")).read_text())
        for k in BRACKETS
    }
    for code, n in product(codes, RPM_K):
        load = f"N{code}R{n}"
        name = f"NLA{load}h{mesh_um}n{10 * n}"
        rec = fields[name]
        model = structures[rec["source"]]
        geom = model["geometry"]
        src = mrf[load]
        if not (
            float(rec["load_N"]) > 0
            and rec["source"] == f"A{load}h{mesh_um}"
            and model["load"] == load + ".csv"
            and isclose(model["h"], mesh_um / 1000, abs_tol=1e-8)
            and float(rec["rpm"]) == float(src["rpm"]) == n * 1000
            and isclose(float(src["flow_L_min"]), 4.27 * n / 54, abs_tol=5.1e-6)
            and float(rec["interference_diametral_um"]) == 0
            and float(rec["modulus_GPa"]) == 1
            and float(rec["air_scale"]) == 1
            and config["flow"][load]["nominal_key"] == code
        ):
            raise ValueError("Inconsistent mesh, source or speed " + name)
        path = field_dir / (name + ".npz")
        force = -float(src["axial_N"])
        for info in sweep(path, geom, supports, {load: force}, gaps=(0.30,)):
            if not (
                isclose(info["stress_MPa"], float(rec["peak_MPa"]), rel_tol=1e-8)
                and info["rpm"] == n * 1000
                and info["field"] == name
            ):
                raise ArithmeticError("Check the displacement field " + name)
            yield {
                "geometry": code,
                "load_L_min": float(src["flow_L_min"]),
                "applied_N": float(rec["load_N"]),
                **info,
            }


def select_mount(rows, code, name):
    group = [r for r in rows if r["geometry"] == code and r["support"] == name]
    if sorted(float(r["rpm"]) for r in group) != [1000 * n for n in RPM_K]:
        raise ValueError("Missing or duplicated load nodes for " + code + " " + name)
    return Support(group)


def calculator_nodes(rows, codes, mesh_um=102):
    """Pass identical FEM nodes and support assumptions to the offline calculator."""
    result = {}
    ids = {r["geometry"] for r in rows}
    if (
        mesh_um not in (75, 102)
        or not ids
        or not ids.issubset(set(codes))
        or len(rows) != len(ids) * len(BRACKETS) * len(RPM_K)
    ):
        raise ValueError("Check the supported rotor list and mechanical nodes")
    for row in rows:
        code = row["geometry"]
        n = int(float(row["rpm"]) / 1000)
        expected = f"N{code}R{n}"
        if (
            row["load_case"] != expected
            or row["field"] != f"NLA{expected}h{mesh_um}n{10 * n}"
            or not isclose(float(row["build_gap_mm"]), 0.30)
            or not isclose(float(row["load_L_min"]), 4.27 * n / 54, abs_tol=5.1e-6)
        ):
            raise ValueError("Mismatched mechanical data for " + expected)
    for k in sorted(ids):
        result[k] = {}
        for label in BRACKETS:
            mount = select_mount(rows, k, label)
            result[k][label] = [
                {"rpm": n, **v} for n, v in zip(mount.n, mount.val, strict=True)
            ]
    return result


def operating_points(curve, mount, hz, limit=LIMIT, *, reserve=0.10):
    motor = Motor()
    stop = best(curve, motor, hz, limit, bins=400)
    for cap in (None, 8.0, 10.0, 12.0):
        n, source = mount.first_boundary(reserve, cap)
        record = {
            "hz": hz,
            "ceiling_A": limit,
            "reserve_mm": reserve,
            "stress_cap_MPa": cap,
            "drive_Pa": stop["pa"],
            "drive_rpm": stop["rpm"],
            "drive_reason": stop["active"],
            "structure_rpm": n,
            "structure_reason": source,
        }
        metrics = dict.fromkeys(
            (
                "rpm",
                "pa",
                "rms_A",
                "copper_W",
                "bus_W",
                "stress_MPa",
                "floor_mm",
                "side_mm",
                "top_to_pad_mm",
                "loadline_N",
                "mount_N",
                "loadline_L_min",
                "load_spec_L_min",
            )
        )
        if n is not None and stop["rpm"] >= mount.n[0]:
            speed = min(stop["rpm"], n)
            air = steady(curve, motor, hz, speed)
            f = mount(speed)
            if air is None or air["rms_A"] > limit + 1e-7:
                raise ArithmeticError("Electrical limit exceeded")
            if (cap is not None and f["stress_MPa"] > cap + 1e-6) or min(
                f[k] for k in ("floor_mm", "side_mm", "top_to_pad_mm")
            ) < reserve - 1e-8:
                raise ArithmeticError("Unexpected gap or stress")
            for k in ("rpm", "pa", "rms_A", "copper_W", "bus_W"):
                metrics[k] = air[k]
            for k in ("stress_MPa", "floor_mm", "side_mm", "top_to_pad_mm"):
                metrics[k] = f[k]
            metrics.update(
                loadline_N=air["thrust"],
                mount_N=f["down_N"],
                loadline_L_min=air["q"],
                load_spec_L_min=4.27 * speed / 54000,
            )
            reason = stop["active"] if speed < n else source
        else:
            reason = "outside_screen"
        yield {**record, "active": reason, **metrics}


def compare(root, codes, field_dir=None, fine=False):
    if (
        not codes
        or len(codes) != len(set(codes))
        or not all(k.isalnum() for k in codes)
    ):
        raise ValueError("Check rotor names")
    folder = root / "Moving/Families"
    prefix = "mounted_fine" if fine else "mounted"
    mesh_um = 75 if fine else 102
    target = folder / (prefix + "_nodes.csv")
    if field_dir is not None:
        save(target, list(nodal_rows(root, codes, field_dir, mesh_um)))
    rows = data(target)
    for row in rows:
        k = row["geometry"]
        n = int(float(row["rpm"]) / 1000)
        if row["field"] != f"NLAN{k}R{n}h{mesh_um}n{10 * n}":
            raise ValueError("Unexpected structural field in " + str(target))
    table = moving_table(root)
    output = []
    for key in codes:
        c = make_curve(samples(table, key), AREA)
        for name in BRACKETS:
            model = select_mount(rows, key, name)
            for hz, res in product(FREQUENCIES, (0.1, 0.15)):
                for load in operating_points(c, model, hz, reserve=res):
                    output.append(
                        {"geometry": key, "support": name, "CdA_mm2": AREA, **load}
                    )
    save(folder / (prefix + "_limits.csv"), output)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    p.add_argument("--field-dir", type=Path)
    p.add_argument("--fine", action="store_true", help="Use the 0.075 mm series")
    compare(**vars(p.parse_args()))
