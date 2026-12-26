"""Offline benchmark with exact speed and winding state each 10 ms.

Quantize the requested duty to the timer, check a conservative frozen-speed
RMS before every block and propagate the winding current over every period.
No sensor, MCU or hardware interface. An ideal state estimate and known
parameters are required. Only performance metrics are saved.
"""

import argparse
import json
from dataclasses import replace
from itertools import product
from math import ceil, sqrt
from pathlib import Path

from carrier import CARRIERS, pressure_times, pulse, pwm_duty, select_command, step
from electrical import AREA, LIMIT, REFERENCE_PA, fixed_pwm, save
from operating import Curve, best
from slew import frozen_rest
from winding import Motor, cycle


def highest(m, rpm, hz, initial, upper, limit):
    """Largest per-mille setting whose initial and periodic RMS both fit."""
    if not (0 <= upper <= 1000 and 0 < limit):
        raise ValueError("Invalid ceiling")
    low, high = -1, upper + 1
    while high > low + 1:
        t = (low + high) // 2
        if frozen_rest(m, rpm, hz, pwm_duty(hz, t), initial) <= limit:
            low = t
        else:
            high = t
    if low < 0:
        raise ArithmeticError("Residual current too high even at zero command")
    return low


def regulate(c, m, hz, J, pa, limit=LIMIT, interval_ms=10, timeout_ms=10000):
    """Approach the target without deliberately commanding more than the final duty."""
    if not (0 < J and interval_ms >= 1 and timeout_ms > interval_ms):
        raise ValueError("Invalid time scale or inertia")
    bound = best(c, m, hz, limit, bins=400)
    if bound["pa"] <= pa:
        return {"status": "unreachable_" + bound["active"]}
    terminal = select_command(c, m, hz, c.speed_at(pa))
    duty = pwm_duty(hz, terminal)
    eq = fixed_pwm(c, m, hz, duty)
    if eq is None or eq["pa"] > pa + 1e-5 or eq["rms_A"] > limit + 1e-7:
        raise ValueError("Unexpected quantized equilibrium")
    speed = i = peak = peak_rms = heat = power = 0.0
    count = previous = 0
    history = []
    for tick in range(0, timeout_ms, interval_ms):
        level = highest(m, speed, hz, i, terminal, limit)
        # The same initial small command as the linear comparison.
        if tick == 0:
            level = min(1, level)
        if level < previous:
            raise ArithmeticError("Non-increasing speed margin")
        previous = level
        if level == terminal:
            safe = frozen_rest(m, min(speed, eq["rpm"]), hz, duty, i)
            if max(peak_rms, safe) > limit + 1e-7:
                raise ArithmeticError("Period RMS limit exceeded")
            static = min(speed, eq["rpm"])
            first_peak = pulse(m, static, 1 / hz, duty, i).peak_A
            last_peak = cycle(m, static, hz, duty).peak_A
            timing = pressure_times(c, m, hz, J, duty, history, eq["pa"])
            return {
                "status": "reached",
                "steady_Pa": eq["pa"],
                "steady_rpm": eq["rpm"],
                "steady_rms_A": eq["rms_A"],
                "steady_copper_W": eq["copper_W"],
                "final_command_ms": 1000 * count / hz,
                "rpm_at_command": speed,
                "pre_hold_peak_A": peak,
                "peak_bound_A": max(peak, first_peak, last_peak),
                "pre_hold_max_rms_A": peak_rms,
                "max_bound_A": max(peak_rms, safe),
                "pre_hold_copper_J": heat,
                "pre_hold_bus_J": power,
                **timing,
            }
        end = ceil((tick + interval_ms) * hz / 1000 - 1e-9)
        d = pwm_duty(hz, level)
        while count < end:
            speed, p = step(m, c, speed, i, d, hz, J)
            i = p.end_A
            peak = max(peak, p.peak_A)
            peak_rms = max(peak_rms, sqrt(p.square_A2s * hz))
            heat += m.resistance * p.square_A2s
            power += m.bus_V * p.source_As
            count += 1
        if peak_rms > limit + 1e-7:
            raise ArithmeticError("Check controller time resolution")
        history.append({"actual_ms": count * 1000 / hz, "rpm": speed, "copper_J": heat})
    return {"status": "no_terminal_within_timeout"}


def cases(wide):
    for hz, pa in product(CARRIERS, (REFERENCE_PA, 3000.0, 3500.0)):
        yield hz, pa, Motor(), LIMIT
        if not wide or hz not in (50000, 100000, 200000):
            continue
        if pa == 3000:
            for v, L in product((10.5, 11.1, 12.6), (5.0, 20.0, 50.0)):
                if (v, L) != (11.1, 20.0):
                    yield hz, pa, replace(Motor(), bus_V=v, inductance_uH=L), LIMIT
            for limit in (0.7, 0.8):
                yield hz, pa, Motor(), limit


def study(root, wide=False):
    c = Curve.read(root / "Analysis/Moving/fan_map.csv", AREA)
    a = json.loads((root / "Checks/print.json").read_text())
    J = a["polar_kg_m2"]
    rows = []
    for hz, pa, m, lim in cases(wide):
        r = regulate(c, m, hz, J, pa, lim)
        rows.append(
            {
                "geometry": a["design"],
                "hz": hz,
                "target_Pa": pa,
                "V": m.bus_V,
                "L_uH": m.inductance_uH,
                "ceiling_A": lim,
                "interval_ms": 10,
                "J_kg_m2": J,
                **r,
            }
        )
        print(
            round(hz),
            pa,
            m.bus_V,
            m.inductance_uH,
            lim,
            r["status"],
            r.get("t95_ms"),
            flush=True,
        )
    columns = dict.fromkeys(k for row in rows for k in row)
    save(
        root / "Analysis/Moving/Electrical/regulated.csv",
        [{**columns, **r} for r in rows],
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--wide", action="store_true")
    study(**vars(ap.parse_args()))
