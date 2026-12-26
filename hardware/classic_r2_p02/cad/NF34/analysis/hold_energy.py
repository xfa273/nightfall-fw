"""Matched-suction comparison from rest through the specified hold time.

The timing begins at rest. The same steady pressure is then maintained for
the same duration on both rotors, regardless of unequal acceleration times.
This is an electrical comparison, not permission to run for those durations.
Air and speed are quasi-steady at each step. The inertia includes only the
printed rotor. Shaft, armature, air spin-up and stopping are excluded.
"""

import argparse
import json
from math import isfinite
from pathlib import Path

from electrical import AREA, HZ, LIMIT, REFERENCE_PA, save
from operating import Curve, best, ramp, steady
from runup import integrate
from winding import Motor

TARGETS = REFERENCE_PA, 2000.0, 3000.0, 3500.0, 4000.0


def benefit(extra_start_j, saved_w):
    """When does the rim save energy? Return strict inequalities at a crossing."""
    if not (isfinite(extra_start_j) and isfinite(saved_w)):
        raise ValueError("Finite energy and power required")
    if saved_w == 0:
        return ("always" if extra_start_j < 0 else "never"), None
    if saved_w > 0:
        if extra_start_j < 0:
            return "always", None
        return "after", extra_start_j / saved_w
    if extra_start_j >= 0:
        return "never", None
    return "before", extra_start_j / saved_w


def ledger(a, b):
    """All savings positive in favour of b, the rimmed part."""
    out = {}
    for kind in ("copper", "bus"):
        extra = b[kind + "_J"] - a[kind + "_J"]
        saved = a[kind + "_W"] - b[kind + "_W"]
        when, delay = benefit(extra, saved)
        out.update(
            {
                kind + "_added_start_J": extra,
                kind + "_saved_hold_W": saved,
                kind + "_saving": when,
                kind + "_break_even_s": delay,
            }
        )
        for time in (0.25, 0.5, 1, 2, 5):
            out[f"{kind}_saved_after_{time}s_J"] = time * saved - extra
    return out


def point(curve, motor, inertia, hz, target, strategy, steps):
    n = curve.speed_at(target)
    e = steady(curve, motor, hz, n)
    if e is None or e["rms_A"] >= LIMIT + 1e-8:
        raise ValueError("Cannot maintain the target")
    if strategy == "fast":
        rise = ramp(curve, motor, hz, LIMIT, inertia, n, steps)
    elif strategy == "min_copper":
        rise = integrate(curve, motor, hz, LIMIT, inertia, n, 0, steps)
    else:
        raise ValueError(strategy)
    useful = e["pa"] * e["q"] / 60000.0
    if not 0 <= useful < e["shaft_W"] < e["bus_W"]:
        raise ArithmeticError("Check pressure power and units")
    return {
        "inertia_kg_m2": inertia,
        **{
            k: e[k]
            for k in ("rpm", "q", "duty", "rms_A", "copper_W", "bus_W", "shaft_W")
        },
        "air_W": useful,
        "static_to_shaft": useful / e["shaft_W"],
        "static_to_bus": useful / e["bus_W"],
        "Pa_per_W": e["pa"] / e["bus_W"],
        **{k: rise[k] for k in ("seconds", "copper_J", "bus_J")},
    }


def printed(folder, label):
    f = folder / "print.json"
    a = json.loads(f.read_text())
    if a["part"] != label + "-097" or a["nominal_bore_mm"] != 0.97:
        raise ValueError(f"Wrong part in {f}")
    j = float(a["polar_kg_m2"])
    if not j > 0:
        raise ValueError("Check polar inertia")
    return j


def evaluate(package, steps=360, economy=False):
    a = package / "Analysis"
    control = a / "Comparison" / "NF34P"
    rotor = {
        "NF34P": (control, printed(control, "NF34P")),
        "NF34C": (a, printed(package / "Checks", "NF34C")),
    }
    m = Motor()
    points, comparison, tested = [], [], []
    curves = {
        k: Curve.read(path / "Moving/fan_map.csv", AREA)
        for k, (path, _) in rotor.items()
    }
    for f in HZ:
        top = {k: best(c, m, f, LIMIT, bins=400) for k, c in curves.items()}
        for target in TARGETS:
            common = {
                "hz": f,
                "CdA_mm2": AREA,
                "limit_A": LIMIT,
                "pressure_Pa": target,
                "steps": steps,
            }
            flags = {k: target < r["pa"] - 0.1 for k, r in top.items()}
            tested.append({**common, **{k + "_reachable": v for k, v in flags.items()}})
            for strategy in ("fast", "min_copper") if economy else ("fast",):
                matched = {}
                for k, c in curves.items():
                    if not flags[k]:
                        continue
                    p = point(c, m, rotor[k][1], f, target, strategy, steps)
                    points.append({**common, "strategy": strategy, "part": k, **p})
                    matched[k] = p
                if len(matched) == 2:
                    p, r = matched["NF34P"], matched["NF34C"]
                    comparison.append(
                        {
                            **common,
                            "strategy": strategy,
                            "extra_start_s": r["seconds"] - p["seconds"],
                            **ledger(p, r),
                        }
                    )
    dest = a / "Moving/Electrical"
    save(dest / "hold_limits.csv", tested)
    save(dest / "hold_points.csv", points)
    save(dest / "hold_energy.csv", comparison)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("package", type=Path)
    ap.add_argument("--economy", action="store_true")
    ap.add_argument("--steps", type=int, default=360)
    evaluate(**vars(ap.parse_args()))
