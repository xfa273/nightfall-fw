"""Compare a fixed ramp and ideal RMS feedback at the same quantized load.

No device I/O. In particular, a 70% ramp is included to interpret a previous
observation. The integration of that example is unrestricted by the current
and stress screens and it must never be interpreted as a drive command.
"""

import argparse
import json
from dataclasses import replace
from math import isclose
from pathlib import Path

from carrier import CARRIERS, pwm_duty, select_command, simulate
from contact_gap import data
from electrical import AREA, LIMIT, REFERENCE_PA, fixed_pwm, save
from loaded_drive import caps
from ranking import make_curve, moving_table, samples
from regulated import regulate
from winding import Motor, cycle


def trials():
    nominal = Motor()
    for f in CARRIERS:
        for goal in (None, REFERENCE_PA, 3000.0, 3500.0):
            yield f, goal, nominal, 1.0
        if f in (100000, 200000):
            heavy = replace(nominal, bus_V=12.6, inductance_uH=5.0)
            for goal in (None, 3000.0):
                yield f, goal, heavy, 1.0
            yield f, 3000.0, nominal, 1.25


def evaluate(curve, J, cap, hz, target, motor, scale=1.0):
    """Compare period RMS and time to 95% of each rounded steady-pressure target."""
    if J <= 0 or cap < 32000 or scale <= 0:
        raise ValueError("Check inertia and comparison speed")
    level = (
        700
        if target is None
        else select_command(curve, motor, hz, curve.speed_at(target))
    )
    duty = pwm_duty(hz, level)
    eq = fixed_pwm(curve, motor, hz, duty)
    if (
        not eq
        or eq["rpm"] < curve.speeds[0]
        or (target is not None and eq["pa"] > target + 1.0e-6)
    ):
        raise ValueError("Cannot represent the quantized equilibrium")
    J = J * scale
    linear, history = simulate(curve, motor, hz, level, J)
    if (
        abs(linear["electrical_residual_J"]) > max(1.0e-5, linear["bus_J"] * 1.0e-4)
        or not isclose(linear["steady_Pa"], eq["pa"], abs_tol=1.0e-6)
        or not isclose(
            linear["max_period_rms_A"], max(s["max_period_rms_A"] for s in history)
        )
        or linear["max_10ms_rms_A"] > linear["max_period_rms_A"] + 1.0e-7
        or linear["t95_ms"] <= linear["t90_ms"]
    ):
        raise ArithmeticError("Check linear ramp energy, current or response time")
    hold = cycle(motor, 0, hz, duty)
    row = {
        "hz": hz,
        "V": motor.bus_V,
        "L_uH": motor.inductance_uH,
        "J_kg_m2": J,
        "inertia_scale": scale,
        "case": "previous_duty" if target is None else "equal_pressure",
        "target_Pa": target,
        "quantized_duty": duty,
        "steady_Pa": eq["pa"],
        "steady_rpm": eq["rpm"],
        "steady_rms_A": eq["rms_A"],
        "steady_mean_A": eq["mean_A"],
        "steady_peak_A": eq["peak_A"],
        "steady_copper_W": eq["copper_W"],
        "steady_bus_W": eq["bus_W"],
        "screen_rpm": cap,
        "steady_in_mounted_band": 32000 <= eq["rpm"] <= cap,
        "locked_period_rms_A": hold.rms_A,
        "linear_full_ms": linear["full_ms"],
        "linear_final_ms": linear["time_to_final_command_ms"],
        "linear_hold_ms": linear["hold_ms"],
        "linear_max_period_rms_A": linear["max_period_rms_A"],
        "linear_max_10ms_rms_A": linear["max_10ms_rms_A"],
        "linear_peak_A": linear["peak_A"],
        "linear_time_over_1A_ms": linear["periods_over_1A_ms"],
        "linear_t95_ms": linear["t95_ms"],
        "linear_to_95_J": linear["copper_to_95_J"],
        "linear_residual_J": linear["electrical_residual_J"],
        "feedback_limit_A": LIMIT if target is not None else None,
        "feedback_status": "not_requested",
        **{
            "feedback_" + k: None
            for k in (
                "max_bound_A",
                "peak_bound_A",
                "final_command_ms",
                "t95_ms",
                "copper_to_95_J",
            )
        },
    }
    if target is None:
        return row
    test = regulate(curve, motor, hz, J, target)
    row["feedback_status"] = test["status"]
    if test["status"] == "reached":
        if (
            not isclose(test["steady_Pa"], eq["pa"], abs_tol=1.0e-6)
            or not isclose(test["steady_rms_A"], eq["rms_A"], abs_tol=1.0e-8)
            or test["max_bound_A"] > LIMIT + 1.0e-7
            or test["copper_to_95_J"]
            > motor.resistance * LIMIT**2 * test["t95_ms"] / 1000 + 1.0e-5
        ):
            raise ArithmeticError("Check quantized target or feedback current")
        row.update(
            {"feedback_" + k: v for k, v in test.items() if "feedback_" + k in row}
        )
    return row


def study(root, code):
    if not code.isalnum():
        raise ValueError("Check rotor name")
    folder = root / "Moving/Families"
    ref = json.loads((root / "Comparison/Rotors" / (code + ".json")).read_text())
    if ref["design"] != code or ref["nominal_bore_mm"] != 0.97:
        raise ValueError("Wrong rotor metadata")
    curve = make_curve(samples(moving_table(root), code), AREA)
    limit = min(
        v[0]
        for v in caps(
            {
                102: data(folder / "mounted_nodes.csv"),
                75: data(folder / "mounted_fine_nodes.csv"),
            },
            code,
        ).values()
    )
    out = []
    for f, g, m, j in trials():
        r = evaluate(curve, ref["polar_kg_m2"], limit, f, g, m, j)
        print(
            code,
            round(f),
            g,
            m.bus_V,
            m.inductance_uH,
            j,
            round(r["linear_max_period_rms_A"], 4),
            r["feedback_status"],
            r["feedback_t95_ms"],
            flush=True,
        )
        out.append({"geometry": code, **r})
    save(root / "Moving/Start" / (code + ".csv"), out)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    args = p.parse_args()
    for k in args.codes:
        study(args.root, k)
