"""Vary the closed disk diameter at approximately equal rim speed.

This fixed-flow screen is independent of the leakage-curve optimization.
The smaller disk spins faster, changing back EMF and the allowable motor
duty. Compare the calculated torques without rescaling them by fan laws.
"""

import argparse
import json
from dataclasses import replace
from math import isclose, pi
from pathlib import Path

from electrical import HZ, save
from operating import Air
from ranking import moving_table
from selection import read
from winding import Motor, at_speed

RADII = {
    135: 13.55,
    141: 14.10,
    147: 14.70,
    152: 15.20,
    157: 15.70,
    161: 16.10,
    164: 16.40,
}
U_REF = 16.55 * 54000 * pi / 30000


def screen_row(radius, fixed, moving):
    a, b = map(Air.from_csv, (fixed, moving))
    speed = radius * b.rpm * pi / 30000
    if not (
        a.rpm == b.rpm
        and isclose(speed, U_REF, rel_tol=0.001)
        and isclose(a.q, b.q)
        and isclose(a.q, 4.27)
        and min(a.torque, b.torque, a.pa, b.pa, a.thrust, b.thrust) > 0
        and fixed["cells"] == moving["cells"]
        and int(fixed["vanes"]) == int(moving["vanes"]) == 14
    ):
        raise ValueError("Use matching 14-vane cases at common rim speed and flow")
    row = {
        "OD_mm": 2 * radius,
        "rpm": b.rpm,
        "U_m_s": speed,
        "side_at_rest_mm": 17 - radius,
        "mrf_Pa": a.pa,
        "mrf_mNm": a.torque,
        "moving_Pa": b.pa,
        "moving_mNm": b.torque,
        "moving_thrust_N": b.thrust,
        "moving_shaft_W": pi * b.rpm * b.torque / 30000,
        "moving_Q_L_min": b.q,
    }
    for v in (10.5, 11.1, 12.6):
        m = replace(Motor(), bus_V=v)
        for hz in (HZ[0], 50000, 100000, 200000):
            p = at_speed(m, hz, b.rpm, b.torque)
            tag = f"{round(10 * v)}_{round(hz)}"
            row["steady_Arms_" + tag] = p.rms_A if p else None
            row["steady_duty_" + tag] = p.duty if p else None
            if v == 11.1 and hz == 100000:
                row.update(
                    copper_W=p.copper_W if p else None,
                    branch_W=p.source_A * v if p else None,
                    Pa_per_branch_W=b.pa / (p.source_A * v) if p else None,
                )
    return row


def summarize(root, strict=False):
    settings = json.loads((root / "cases.json").read_text())
    base = settings["structure"]["C140h169"]["geometry"]
    fields = read(root / "Structure/finite_rotation.csv")
    meshes = read(root / "Structure/elastic.csv")
    fixed = read(root / "transient.csv")
    motion = moving_table(root)
    cases = [("ToU" + str(i), "U" + str(i) + "h169", r) for i, r in RADII.items()]
    cases.append(("VC140h169", "C140h169", 16.55))
    rows = []
    for name, model, r in cases:
        if name not in motion:
            if strict:
                raise ValueError("Missing case " + name)
            continue
        spec = settings["flow"][name]
        geom = settings["structure"][model]["geometry"]
        rpm = int(fixed[name]["rpm"])
        src = "NLA" + name + "h102n" + str(rpm // 100)
        if not (
            spec["nominal_key"] == model
            and spec["field"] == "NL" + model + "n" + str(rpm // 100)
            and spec["assembly_gap"] == 0.3
            and isclose(spec["support_load"], 1.845 * (r / 16.55) ** 2)
            and isclose(spec["R"] + spec["inset"], r)
            and isclose(geom["R"] + geom["inset"], r)
            and {**geom, "R": base["R"]} == base
            and spec["rim_depth"] == geom["rim_depth"]
        ):
            raise ValueError("Unexpected diameter study case " + name)
        if src in fields:
            load = settings["structure"][fields[src]["source"]]
            if (
                load["load"] != name + ".csv"
                or load["geometry"] != geom
                or load["h"] != 0.102
            ):
                raise ValueError("Wrong load or mesh")
        elif strict:
            raise ValueError("Missing fine structural model " + src)
        rows.append(
            {
                "mrf": name,
                "moving": motion[name]["case"],
                "mass_g": float(meshes[model]["cad_volume_mm3"]) * 0.00119,
                "preliminary_MPa": float(fields[spec["field"]]["peak_MPa"]),
                "reloaded_MPa": float(fields[src]["peak_MPa"])
                if src in fields
                else None,
                **screen_row(r, fixed[name], motion[name]),
            }
        )
    if not rows:
        raise ValueError("No diameter data")
    save(root / "Families/diameter.csv", rows)
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--strict", action="store_true")
    for r in summarize(**vars(ap.parse_args())):
        print(
            r["mrf"],
            r["OD_mm"],
            r["rpm"],
            round(r["moving_Pa"]),
            r["steady_Arms_111_100000"],
            r["reloaded_MPa"],
        )
