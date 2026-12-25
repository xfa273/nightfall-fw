"""Pair closed-rim variants at one rotation rate and prescribed flow.

No leakage correction or fan-law extrapolation is used. Pressure, torque
and pressure per torque at this point only help choose candidates for
separate pressure/flow curves. A stress proxy for screening is kept apart
from the current limit and the stress of each reloaded, finer solid mesh.
"""

import argparse
import json
import re
from math import isclose, pi
from pathlib import Path

from electrical import HZ, save
from operating import Air
from ranking import moving_table
from selection import read
from winding import Motor, at_speed

FREQ = (HZ[0], 20e3, 50e3, 100e3, 200e3)


def compare_fixed(mrf, motion, motor=None):
    a, b = map(Air.from_csv, (mrf, motion))
    for pt in (a, b):
        if not (
            pt.rpm == 54000
            and isclose(pt.q, 4.27)
            and pt.torque > 0
            and pt.pa > 0
            and pt.thrust > 0
        ):
            raise ValueError("Supply results at 54000 rpm and 4.27 L/min")
    if mrf["cells"] != motion["cells"] or mrf["vanes"] != motion["vanes"]:
        raise ValueError("Different grids")
    if motor is None:
        motor = Motor()
    row = {
        "mrf_Pa": a.pa,
        "moving_Pa": b.pa,
        "mrf_mNm": a.torque,
        "moving_mNm": b.torque,
        "moving_thrust_N": b.thrust,
        "moving_air_W": b.q * b.pa / 60000,
        "moving_shaft_W": pi * b.rpm * b.torque / 30000,
        "mrf_Pa_per_mNm": a.pa / a.torque,
        "moving_Pa_per_mNm": b.pa / b.torque,
        "min_Pa_per_mNm": min(a.pa / a.torque, b.pa / b.torque),
        "p_change_pct": 100 * (b.pa / a.pa - 1),
        "torque_change_pct": 100 * (b.torque / a.torque - 1),
    }
    for hz in FREQ:
        tag = str(round(hz))
        p = at_speed(motor, hz, b.rpm, b.torque)
        row["rms_A_" + tag] = p.rms_A if p else None
        if hz == 1e5:
            row.update(
                duty_100k=p.duty if p else None,
                mean_A_100k=p.mean_A if p else None,
                copper_W_100k=p.copper_W if p else None,
                branch_W_100k=motor.bus_V * p.source_A if p else None,
            )
    return row


def dominates(a, b):
    """For both solvers request no less pressure and no more torque."""
    ap = (a["moving_Pa"], a["mrf_Pa"], -a["moving_mNm"], -a["mrf_mNm"])
    bp = (b["moving_Pa"], b["mrf_Pa"], -b["moving_mNm"], -b["mrf_mNm"])
    return ap != bp and all(x >= y for x, y in zip(ap, bp, strict=True))


def summarize(folder, strict=False):
    mrf = read(folder / "transient.csv")
    motion = moving_table(folder)
    fem = read(folder / "Structure/finite_rotation.csv")
    elastic = read(folder / "Structure/elastic.csv")
    matrix = json.loads((folder / "cases.json").read_text())
    rows = []
    for tag in sorted(motion):
        match = re.fullmatch(r"V(C\d{3})h169", tag)
        if not match:
            continue
        code = match[1]
        k = tag[1:]
        g = matrix["flow"][tag]
        s = matrix["structure"][k]
        shape = s["geometry"]
        if not (
            s["h"] == 0.169
            and s["load"] == "LipFull.csv"
            and g["field"] == f"NL{k}n540"
            and shape["n"] == int(motion[tag]["vanes"])
            and isclose(g["support_load"], 1.845)
            and isclose(g["assembly_gap"], 0.30)
            and isclose(g["rim_depth"], shape["roof"] - shape["gap"])
            and isclose(shape["R"] + shape["inset"], 16.55)
        ):
            raise ValueError("Unexpected geometry or load: " + tag)
        old = fem[g["field"]]
        fine_id = "NLA" + tag + "h102n540"
        fine = fem.get(fine_id)
        if strict and not fine:
            raise ValueError("Missing finer stress field for " + tag)
        if fine:
            support = matrix["structure"][fine["source"]]
            if not (
                support["load"] == tag + ".csv"
                and support["geometry"] == shape
                and support["h"] == 0.102
                and float(fine["interference_diametral_um"]) == 0
                and float(fine["rpm"]) == 54000
            ):
                raise ValueError("Wrong finer stress field for " + tag)
        rows.append(
            {
                "geometry": code,
                "mrf": tag,
                "moving": motion[tag]["case"],
                "vanes": shape["n"],
                "lean_deg": shape["lean"],
                "r1_mm": shape["root"],
                "height_mm": shape["rim_depth"],
                "thickness_mm": shape["t"],
                "disc_mm": shape["disc_thickness"],
                "rim_width_mm": shape["inset"],
                "foot_mm": shape["foot"],
                "mass_g": float(elastic[k]["cad_volume_mm3"]) * 0.00119,
                "preliminary_peak_MPa": float(old["peak_MPa"]),
                "reloaded_peak_MPa": float(fine["peak_MPa"]) if fine else None,
                "reloaded_up_mm": float(fine["max_up_mm"]) if fine else None,
                **compare_fixed(mrf[tag], motion[tag]),
            }
        )
    if not rows:
        raise ValueError("No paired rim studies")
    for r in rows:
        r["dominated_by"] = " ".join(a["geometry"] for a in rows if dominates(a, r))
    rows.sort(key=lambda r: -r["min_Pa_per_mNm"])
    for i, r in enumerate(rows):
        r["ratio_order"] = i + 1
    save(folder / "Families/rim_screen.csv", rows)
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--strict", action="store_true")
    q = ap.parse_args()
    out = summarize(q.folder, q.strict)
    for item in out:
        print(
            item["geometry"],
            round(item["moving_Pa"]),
            round(item["moving_mNm"], 4),
            round(item["min_Pa_per_mNm"]),
        )
