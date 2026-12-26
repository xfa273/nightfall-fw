"""Winding-energy and time trade-off for an ideal speed-dependent current limit.

Minimize ∫(P_copper + penalty_W) dt from rest to a specified rpm. A positive
penalty is a price on elapsed seconds, not an additional physical heat source.
Optimize per increment of angular momentum. This assumes quasi-steady load
and PWM for each speed, no static breakaway torque and no acceleration of
fluid or motor inertia. No device access or open-loop command generation.
"""

import argparse
import json
from math import inf, isfinite, pi
from pathlib import Path

from electrical import AREA, BASE, LIMIT, REFERENCE_PA, save
from operating import Curve, best, ramp
from scipy.optimize import minimize_scalar
from winding import Motor, cycle, under_limit


def choose(m, hz, speed, load_mNm, limit, penalty_W, subdivisions=20):
    """Select the minimum cost per unit of net motor torque, including boundaries."""
    if penalty_W < 0 or subdivisions < 4:
        raise ValueError("Nonnegative time penalty and a nontrivial search required")
    cap = under_limit(m, hz, speed, limit)
    idle = m.drag_A + load_mNm / m.k
    if cap.mean_A <= idle:
        raise ValueError("Insufficient torque")

    def cost(duty):
        p = cycle(m, speed, hz, duty)
        return (p.copper_W + penalty_W) / (p.mean_A - idle) if p.mean_A > idle else inf

    ds = [cap.duty * j / subdivisions for j in range(subdivisions + 1)]
    vals = [cost(d) for d in ds]
    # Always inspect the last interval. A minimum can occur just below
    # the RMS constraint even if the sampled values are decreasing there.
    sections = [(ds[-2], ds[-1])]
    for j in range(1, subdivisions):
        if isfinite(vals[j]) and vals[j - 1] >= vals[j] <= vals[j + 1]:
            sections.append((ds[j - 1], ds[j + 1]))
    value = vals[-1]
    result = cap
    for bounds in sections:
        sol = minimize_scalar(
            cost, method="bounded", bounds=bounds, options={"xatol": 1e-10}
        )
        if sol.success and sol.fun < value:
            value = sol.fun
            result = cycle(m, speed, hz, sol.x)
    assert result.rms_A <= limit + 1e-9 and result.mean_A > idle
    return result


def integrate(curve, motor, hz, limit, inertia, rpm, penalty, steps=180):
    best_point = best(curve, motor, hz, limit, bins=220)
    if not (0 < rpm < best_point["rpm"] and steps >= 2 and inertia > 0):
        raise ValueError("Need a target strictly below the reachable equilibrium")
    total_time = heat = input_energy = 0
    peak_amp = peak_rms = 0
    for i in range(steps):
        speed = (i + 0.5) * rpm / steps
        load = curve.torque(speed)
        amps = choose(motor, hz, speed, load, limit, penalty)
        available = motor.k * (amps.mean_A - motor.drag_A) - load
        dt = inertia * (rpm * pi / (30 * steps)) / (0.001 * available)
        heat += dt * amps.copper_W
        input_energy += dt * amps.source_A * motor.bus_V
        total_time += dt
        peak_amp = max(peak_amp, amps.peak_A)
        peak_rms = max(peak_rms, amps.rms_A)
    return {
        "seconds": total_time,
        "copper_J": heat,
        "bus_J": input_energy,
        "highest_cycle_A_rms": peak_rms,
        "highest_peak_A": peak_amp,
    }


def tradeoff(folder, inertia, steps):
    curve = Curve.read(folder / "fan_map.csv", AREA)
    m = Motor()
    records = []
    for hz in BASE:
        reachable = best(curve, m, hz, LIMIT, bins=220)["rpm"]
        for rpm in (curve.speed_at(REFERENCE_PA), 50000.0):
            if rpm >= reachable - 1:
                continue
            fast = ramp(curve, m, hz, LIMIT, inertia, rpm, steps=steps)
            for price in (0.0, 0.3, 1.0, 2.0):
                alt = integrate(curve, m, hz, LIMIT, inertia, rpm, price, steps)
                assert alt["seconds"] >= fast["seconds"] - 1e-9
                assert alt["copper_J"] <= fast["copper_J"] + 1e-8
                records.append(
                    {
                        "hz": hz,
                        "limit_A_rms": LIMIT,
                        "inertia_kgm2": inertia,
                        "target_rpm": rpm,
                        "target_Pa": curve(rpm).pa,
                        "steps": steps,
                        "time_price_W": price,
                        "fastest_seconds": fast["seconds"],
                        "fastest_copper_J": fast["copper_J"],
                        "fastest_bus_J": fast["bus_J"],
                        "extra_seconds": alt["seconds"] - fast["seconds"],
                        "saved_copper_pct": 100
                        * (1 - alt["copper_J"] / fast["copper_J"]),
                        **alt,
                    }
                )
    save(folder / "Electrical/runup_tradeoff.csv", records)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("--steps", type=int, default=180)
    a = ap.parse_args()
    root = (
        a.analysis.parent.parent if a.analysis.name == "Moving" else a.analysis.parent
    )
    props = json.loads((root / "Checks/print.json").read_text())
    tradeoff(a.analysis, props["polar_kg_m2"], a.steps)
