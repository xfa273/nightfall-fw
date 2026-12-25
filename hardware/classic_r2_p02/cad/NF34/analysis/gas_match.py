"""Pressure-matched comparison of air models on the same Q/n line.

Only moving meshes at 32, 50, 54 and 67 krpm are used for interpolation.
The 294.16 K wall cases are single-point comparisons. The two rotors run
at different speeds (hence different volume rates) at a common pressure.
This is a sensitivity test, not a new leakage model or a temperature rating.
"""

import argparse
import re
from math import isclose
from pathlib import Path

from electrical import HZ, REFERENCE_PA, save
from operating import Air, steady
from ranking import moving_table
from selection import FixedRatio, read
from winding import Motor, at_speed

SPEEDS = (32, 50, 54, 67)
WINDS = (HZ[0], 50000, 100000, 200000)
TARGETS = (REFERENCE_PA, 2000.0, 2500.0, 3000.0, 4000.0)


def pair_tables(base, gas):
    for tag, v in gas.items():
        if v["moving_grid"] != "True":
            continue
        name = v["source"]
        if name not in base:
            raise ValueError("Missing non-compressible reference for " + name)
        k = base[name]
        if int(v["rpm"]) != int(k["rpm"]) or not isclose(
            float(v["flow_L_min"]), float(k["flow_L_min"]), abs_tol=1.0e-5
        ):
            raise ValueError("Mismatched speed or inlet volume rate")
        adiabatic = not v["wall_K"]
        wall = "adiabatic" if adiabatic else "wall_" + v["wall_K"]
        row = {"case": tag, "source": name, "ref_case": k["case"], "walls": wall}
        for label, w in [("gas", v), ("constant", k)]:
            a = Air.from_csv(w)
            if min(a.rpm, a.pa, a.torque, a.thrust) <= 0:
                raise ValueError("Check signs and units")
            row.update(rpm=a.rpm, Q_L_min=a.q)
            row[label + "_Pa"] = a.pa
            row[label + "_mNm"] = a.torque
            row[label + "_axial_N"] = -a.thrust
            for hz in WINDS:
                p = at_speed(Motor(), hz, a.rpm, a.torque)
                row[f"{label}_{round(hz)}_rms_A"] = p.rms_A if p else None
        for field in ("Pa", "mNm", "axial_N"):
            row["change_pct_" + field] = 100 * (
                row["gas_" + field] / row["constant_" + field] - 1
            )
        yield row


def paired_curve(base, gas, key):
    same = []
    ideal = []
    for n in SPEEDS:
        name = f"N{key}R{n}"
        valid = [
            v
            for v in gas.values()
            if v["source"] == name and not v["wall_K"] and v["moving_grid"] == "True"
        ]
        if not valid:
            raise ValueError("No adiabatic calculation for " + name)
        entry = max(valid, key=lambda r: int(r["revs"]))
        same.append(Air.from_csv(base[name]))
        ideal.append(Air.from_csv(entry))
    return {"incompressible": FixedRatio(same), "adiabatic": FixedRatio(ideal)}


def pressure_table(curves, targets=TARGETS, frequencies=WINDS):
    motor = Motor()
    for model in ("incompressible", "adiabatic"):
        c, p = [curves[key][model] for key in ("C140", "M150")]
        for target in targets:
            if not all(s.knots[0].pa <= target <= s.knots[-1].pa for s in (c, p)):
                continue
            for hz in frequencies:
                row = {"air": model, "target_Pa": target, "hz": hz}
                valid = True
                for key, curve in [("C", c), ("P", p)]:
                    n = curve.speed_at(target)
                    state = steady(curve, motor, hz, n)
                    if state is None:
                        valid = False
                        break
                    for var in [
                        "rpm",
                        "q",
                        "torque",
                        "duty",
                        "mean_A",
                        "rms_A",
                        "copper_W",
                        "bus_W",
                    ]:
                        row[key + "_" + var] = state[var]
                if not valid:
                    continue
                for var in ["torque", "copper_W", "bus_W"]:
                    row["reduction_pct_" + var] = 100 * (
                        1 - row["C_" + var] / row["P_" + var]
                    )
                yield row


def complete_maps(base, gas):
    """Admit only rotors with a CFD pair at every required speed."""
    runs = set()
    for v in gas.values():
        if v["moving_grid"] == "True" and not v["wall_K"]:
            runs.add(v["source"])
    codes = {m[1] for k in runs if (m := re.fullmatch(r"N([A-Z0-9]+)R54", k))}
    for code in sorted(codes):
        if all(f"N{code}R{n}" in runs for n in SPEEDS):
            yield code, paired_curve(base, gas, code)


def rotor_rows(maps, targets=TARGETS, frequencies=WINDS):
    """Preserve Q/n, even if the flow at a given pressure varies across rotors."""
    motor = Motor()
    for code, curves in maps.items():
        for name, curve in curves.items():
            for target in targets:
                if not curve.knots[0].pa <= target <= curve.knots[-1].pa:
                    continue
                speed = curve.speed_at(target)
                for hz in frequencies:
                    p = steady(curve, motor, hz, speed)
                    if p is None:
                        continue
                    if not isclose(p["pa"], target, abs_tol=1.0e-5):
                        raise ArithmeticError("Wrong interpolated pressure")
                    yield {
                        "geometry": code,
                        "air": name,
                        "target_Pa": target,
                        "hz": hz,
                        "rpm": speed,
                        "q_L_min": p["q"],
                        "torque_mNm": p["torque"],
                        "duty": p["duty"],
                        "rms_A": p["rms_A"],
                        "mean_A": p["mean_A"],
                        "copper_W": p["copper_W"],
                        "bus_W": p["bus_W"],
                    }


def study(analysis):
    gas = read(analysis / "Gas/summary.csv")
    base = moving_table(analysis)
    points = list(pair_tables(base, gas))
    curves = dict(complete_maps(base, gas))
    if not {"C140", "M150"} <= curves.keys():
        raise ValueError("Incomplete reference maps")
    targets = list(pressure_table(curves))
    if len(points) < 10 or not any(
        r["target_Pa"] == 3000 and r["air"] == "adiabatic" for r in targets
    ):
        raise ValueError("Incomplete gas comparison")
    save(analysis / "Gas/paired.csv", points)
    save(analysis / "Gas/same_pressure.csv", targets)
    save(analysis / "Gas/rotor_targets.csv", list(rotor_rows(curves)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    study(**vars(ap.parse_args()))
