"""Generate frequency, leakage, motor sensitivity and run-up comparisons.

This is an offline calculation. No timer or driver is programmed. The
speed-dependent limit assumes winding current and speed feedback. It
does not turn fixed PWM duty into a current limiter.
"""

import argparse
import csv
import json
from dataclasses import asdict, replace
from itertools import product
from math import isfinite
from pathlib import Path

from operating import GRAVITY, Curve, best, ramp, steady
from winding import Motor, cycle, under_limit

CLOCK = 100_000_000
PRESCALER_ARR = [
    (99, 1000),
    (0, 9999),
    (0, 4999),
    (0, 3999),
    (0, 2499),
    (0, 1999),
    (0, 1249),
    (0, 999),
    (0, 499),
]
HZ = tuple(CLOCK / ((p + 1) * (a + 1)) for p, a in PRESCALER_ARR)
BASE = (HZ[0], 20000.0, 25000.0, 50000.0, 100000.0, 200000.0)
AREA = 0.90
LIMIT = 0.95
REFERENCE_PA = 400 * GRAVITY / 3


def save(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fp:
        out = csv.DictWriter(fp, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def fixed_pwm(curve, m, hz, duty):
    def surplus(n):
        return m.k * (cycle(m, n, hz, duty).mean_A - m.drag_A) - curve.torque(n)

    lo, hi = 0.0, curve.speeds[-1]
    if surplus(lo) <= 0 or surplus(hi) > 0:
        return None
    for _ in range(42):
        x = (lo + hi) * 0.5
        if surplus(x) >= 0:
            lo = x
        else:
            hi = x
    return steady(curve, m, hz, lo)


def scenario(m):
    return {
        "V": m.bus_V,
        "L_uH": m.inductance_uH,
        "R_ohm": m.resistance,
        "k_mNm_A": m.k,
        "drag_A": m.drag_A,
        "diode_V": m.diode_V,
        "brush_V": m.brush_V,
    }


def current_limit(curve, m, hz, limit=LIMIT, rpm=None):
    return {**scenario(m), **best(curve, m, hz, limit, rpm)}


def fmt_point(curve, m, hz, rpm):
    p = steady(curve, m, hz, rpm)
    if p is None:
        return None
    return {**scenario(m), **p, "below_0p95": p["rms_A"] <= LIMIT}


def cases(m):
    for field, values in {
        "k": [0.85 * m.k, 1.15 * m.k],
        "resistance": [3.0, 4.1],
        "drag_A": [0.03, 0.12],
        "inductance_uH": [5.0, 10.0, 50.0],
        "diode_V": [0.25, 0.65],
        "brush_V": [0.25],
        "bus_V": [10.5, 12.6],
    }.items():
        for v in values:
            yield field, replace(m, **{field: v})


def read_map(path):
    groups = {}
    with path.open(encoding="utf-8-sig") as fp:
        for row in csv.DictReader(fp):
            data = [
                float(row[k]) for k in ("rpm", "flow_L_min", "suction_Pa", "torque_mNm")
            ]
            thrust = -float(row["axial_N"])
            if not (isfinite(thrust) and thrust > 0):
                raise ValueError("Expected axial force toward the plate")
            data.append(thrust)
            groups.setdefault(data[0], []).append(data)
    ordered = [sorted(groups[n]) for n in sorted(groups)]
    assert ordered[0][0][0] <= 18000 and ordered[-1][0][0] >= 73000
    assert all(len(row) == 3 and row[0][1] == 0 for row in ordered)
    return ordered


def calculator(
    path,
    output,
    moving=None,
    part="NF34P",
    open_rotor=None,
    *,
    inertia=None,
    variants=None,
    mechanics=None,
    fine_mechanics=None,
):
    if part not in {"NF34P", "NF34C"}:
        raise ValueError(part)
    maps = {"mrf": read_map(path)}
    if moving is not None:
        maps = {"moving": read_map(moving), **maps}
    control = {}
    if open_rotor:
        if part != "NF34C":
            raise ValueError("Select the rimmed rotor for the pair comparison")
        control["mrf"] = read_map(open_rotor / "fan_map.csv")
        if moving is not None:
            control["moving"] = read_map(open_rotor / "Moving/fan_map.csv")
        for method, curve in control.items():
            if not all(
                a[:2] == b[:2]
                for block, ref in zip(curve, maps[method], strict=True)
                for a, b in zip(block, ref, strict=True)
            ):
                raise ValueError("Expected matched flow and speed on both rotors")
    template = Path(__file__).with_name("motor.html").read_text()
    assert template.count("__CONTROL__") == 1
    template = template.replace(
        "__CONTROL__", json.dumps(control, allow_nan=False, separators=(",", ":"))
    )
    if inertia is not None and not inertia > 0:
        raise ValueError("Positive polar moment of inertia required")
    assert template.count("__ROTOR_J__") == 1
    template = template.replace("__ROTOR_J__", json.dumps(inertia, allow_nan=False))
    assert template.count("__NAME__") == 5
    template = template.replace("__NAME__", part)
    if part == "NF34P":
        template = template.replace("NF34P-Design.pdf", "NF34P-Drawing.pdf").replace(
            ">設計と検証</a>", ">製作・組付図</a>"
        )
    assert template.count("__SELECTION_PAGE__") == 1
    template = template.replace(
        "__SELECTION_PAGE__",
        '<a id="selectionPage" href="NF34-Selection.pdf" hidden>選定の要点</a>'
        if variants
        else "",
    )

    assert template.count("__VARIANTS__") == 1
    if variants and (part != "NF34C" or not open_rotor or not moving or not inertia):
        raise ValueError("Alternative maps require the complete C and P comparison")
    template = template.replace(
        "__VARIANTS__",
        json.dumps(variants or {}, allow_nan=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        ),
    )
    assert template.count("__SUPPORT__") == 1
    template = template.replace(
        "__SUPPORT__",
        json.dumps(mechanics or {}, allow_nan=False, separators=(",", ":")).replace(
            "<", r"\u003c"
        ),
    )
    if fine_mechanics and (not mechanics or mechanics.keys() != fine_mechanics.keys()):
        raise ValueError("Both structure resolutions must cover identical rotors")
    assert template.count("__FINE_GEOMETRY__") == 1
    template = template.replace(
        "__FINE_GEOMETRY__",
        json.dumps(
            fine_mechanics or {}, allow_nan=False, separators=(",", ":")
        ).replace("<", r"\u003c"),
    )
    assert template.count("__MAP__") == 1
    output.write_text(
        template.replace(
            "__MAP__", json.dumps(maps, allow_nan=False, separators=(",", ":"))
        )
    )


def compare(path, folder, inertia, cap=50000.0):
    m = Motor()
    systems = {a: Curve.read(path, a) for a in (0.0, 0.20, AREA, 1.50, 2.50)}
    curve = systems[AREA]
    speeds = [
        ("400gf_at_30cm2", curve.speed_at(REFERENCE_PA)),
        ("31k", 31000.0),
        ("reference", cap),
        ("design", 54000.0),
    ]
    pressure = []
    limit = []
    stall = []
    for V, L in product([11.1, 10.5, 12.6], [20.0, 5.0, 10.0, 50.0]):
        mm = replace(m, bus_V=V, inductance_uH=L)
        for hz in HZ:
            for label, n in speeds:
                pt = fmt_point(curve, mm, hz, n)
                if pt:
                    pressure.append({"label": label, **pt})
            for max_A in (0.70, 0.85, LIMIT, 0.99):
                limit.append(current_limit(curve, mm, hz, max_A))
            start = under_limit(mm, hz, 0, LIMIT)
            stall.append(
                {
                    **scenario(mm),
                    "hz": hz,
                    **asdict(start),
                    "shaft_start_mNm": mm.k * (start.mean_A - mm.drag_A),
                }
            )
    save(folder / "fixed_speed.csv", pressure)
    save(folder / "rms_limit.csv", limit)
    save(folder / "blocked_period.csv", stall)
    restrictions = []
    for c in systems.values():
        for freq in BASE:
            for cap_rpm in (cap, None):
                restrictions.append(current_limit(c, m, freq, rpm=cap_rpm))
    save(folder / "leakage.csv", restrictions)
    sensitivity = []
    for hz in BASE:
        for change, mm in [("reference", m), *cases(m)]:
            base = fmt_point(curve, mm, hz, cap)
            sensitivity.append(
                {
                    "change": change,
                    **current_limit(curve, mm, hz),
                    "ref_rpm": cap,
                    "at_ref_rms_A": base["rms_A"] if base else None,
                    "at_ref_duty": base["duty"] if base else None,
                }
            )
    save(folder / "parameter_sensitivity.csv", sensitivity)
    duty = []
    for V, freq in product((10.5, 11.1, 12.6), BASE):
        mm = replace(m, bus_V=V)
        for d in (0.3, 0.5, 0.7):
            p = fixed_pwm(curve, mm, freq, d)
            if p:
                duty.append({**scenario(mm), **p})
    save(folder / "fixed_duty.csv", duty)
    drives = []
    for hz in HZ:
        accessible = best(curve, m, hz, LIMIT)["rpm"]
        for label, n in speeds:
            if n < accessible - 1:
                for ratio in (1.0, 1.10):
                    drives.append(
                        {
                            "label": label,
                            "hz": hz,
                            "rms_ceiling_A": LIMIT,
                            "assumed_inertia_kgm2": inertia * ratio,
                            **ramp(curve, m, hz, LIMIT, inertia * ratio, n, steps=360),
                        }
                    )
    save(folder / "runup.csv", drives)
    timers = []
    for (psc, arr), hz in zip(PRESCALER_ARR, HZ, strict=True):
        p = steady(curve, m, hz, cap)
        # Show the immediately lower existing per-mille timer command.
        duty = max(
            (u * (arr + 1) // 1000 / (arr + 1), u)
            for u in range(1001)
            if u * (arr + 1) // 1000 / (arr + 1) <= p["duty"]
        )
        quant = fixed_pwm(curve, m, hz, duty[0])
        timers.append(
            {
                "psc": psc,
                "arr": arr,
                "per_mille": duty[1],
                "ccr": duty[1] * (arr + 1) // 1000,
                "request_rpm": cap,
                "ideal_duty": p["duty"],
                **quant,
            }
        )
    save(folder / "timers.csv", timers)
    out = {
        "parameters": asdict(m),
        "effective_mm2": AREA,
        "max_rms_A": LIMIT,
        "reference_rpm": cap,
        "inertia_kgm2": inertia,
        "fan_map": path.name,
        "baseline_Pa": REFERENCE_PA,
        "baseline_rpm": curve.speed_at(REFERENCE_PA),
        "ceiling": [best(curve, m, hz, LIMIT) for hz in HZ],
        "at_ref": [steady(curve, m, hz, cap) for hz in HZ],
    }
    (folder / "nominal.json").write_text(
        json.dumps(out, indent=2, allow_nan=False) + "\n"
    )
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("map", type=Path)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--inertia", type=float, required=True)
    ap.add_argument("--reference", type=float, default=50000.0)
    ap.add_argument("--calculator", type=Path)
    ap.add_argument(
        "--moving-map",
        type=Path,
        help="Actual rotation map for the calculator. Use the MRF map as the first argument.",
    )
    ap.add_argument("--part", choices=("NF34P", "NF34C"), default="NF34P")
    ap.add_argument(
        "--open-rotor",
        type=Path,
        help="Analysis folder for the unringed NF34P reference",
    )
    q = ap.parse_args()
    if q.calculator:
        calculator(
            q.map, q.calculator, q.moving_map, q.part, q.open_rotor, inertia=q.inertia
        )
    results = compare(q.map, q.folder, q.inertia, q.reference)
    for row in results["ceiling"]:
        print(
            *(
                round(row[k], 4)
                for k in ("hz", "rpm", "pa", "rms_A", "mean_A", "source_A", "duty")
            ),
            row["active"],
        )
