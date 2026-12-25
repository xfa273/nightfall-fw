"""Screen the fixed final duties of identical open-loop linear ramps.

Use 1-percentage-point spacing at the input. The existing TIM10 resolution
is applied separately. This file is a host-side model, not a duty table for
a board. The RPM and pressure at the end of a ramp can be much smaller than
the steady values. Check both current along the ramp and the duty hold.
"""

import argparse
import json
from dataclasses import replace
from math import ceil, sqrt
from pathlib import Path

from carrier import CARRIERS, pulse, pwm_duty, ramp_update, step
from electrical import AREA, HZ, LIMIT, fixed_pwm, save
from operating import Curve
from winding import Motor, cycle


def common_prefix(full_ms, update=10):
    """Exact shared command prefixes for this set of quantized target duties."""
    if full_ms % 100 or full_ms < 1000 or not 1 <= update <= 10:
        raise ValueError("The 1% grid needs exact nonoverlapping prefix durations")
    sequence = dict(ramp_update(1000, full_ms, update))
    for target in range(10, 1001, 10):
        commands = list(ramp_update(target, full_ms, update))
        if not all(sequence[t] == u for t, u in commands[:-1]):
            raise ValueError("Nonmatching prefix")
        tick, cmd = commands[-1]
        assert cmd == target
        yield tick, target


def frozen_rest(m, n, hz, duty, initial):
    """Conservative RMS at a fixed speed after a duty change.

    The electrical map for one PWM period is monotone and contracting.
    For the frozen back EMF its maximum RMS is attained in the first
    period or asymptotically. At greater RPM, current can only decrease.
    """
    first = pulse(m, n, 1 / hz, duty, initial)
    periodic = cycle(m, n, hz, duty)
    return max(sqrt(first.square_A2s * hz), periodic.rms_A)


def evaluate(c, m, hz, J, full_ms, update=10):
    """All target commands at a given slew rate in a single integration."""
    tests = dict(common_prefix(full_ms, update))
    speed = i = prefix_max = 0.0
    count = 0
    for tick, command in ramp_update(1000, full_ms, update):
        if tick in tests:
            t = tests[tick]
            d = pwm_duty(hz, t)
            eq = fixed_pwm(c, m, hz, d)
            if not eq:
                # At the top end a rising, over-map equilibrium also
                # rules out every greater duty. At the bottom, skip stall.
                if cycle(m, 0, hz, d).mean_A > m.drag_A:
                    return
            else:
                # With this monotone schedule these examples end with
                # positive speed margin to equilibrium. The independent
                # replay checks the chosen rows with the real RL history.
                base = min(speed, eq["rpm"])
                upper = frozen_rest(m, base, hz, d, i)
                resolved = eq["rpm"] >= c.speeds[0]
                yield {
                    "hz": hz,
                    "V": m.bus_V,
                    "L_uH": m.inductance_uH,
                    "J_kg_m2": J,
                    "full_ms": full_ms,
                    "time_to_final_command_ms": tick,
                    "requested_pct": t // 10,
                    "actual_duty": d,
                    "rpm_at_command": speed,
                    "steady_rpm": eq["rpm"],
                    "pa_at_command": c(speed).pa if speed >= c.speeds[0] else None,
                    "steady_Pa": eq["pa"] if resolved else None,
                    "steady_rms_A": eq["rms_A"],
                    "steady_copper_W": eq["copper_W"],
                    "prefix_max_rms_A": prefix_max,
                    "fixed_speed_hold_bound_A": upper,
                    "max_bound_A": max(prefix_max, upper),
                }
        if tick == full_ms:
            break
        duty = pwm_duty(hz, command)
        end = ceil((tick + update) * hz / 1000 - 1.0e-9)
        while count < end:
            speed, p = step(m, c, speed, i, duty, hz, J)
            i = p.end_A
            prefix_max = max(prefix_max, sqrt(p.square_A2s * hz))
            count += 1


def extrema(rows, limit):
    eligible = [
        row
        for row in rows
        if row["max_bound_A"] <= limit and row["steady_Pa"] is not None
    ]
    if not eligible:
        return None
    return max(eligible, key=lambda r: r["steady_Pa"])


def study(root, extra=False):
    folder = root / "Analysis/Moving"
    J = json.loads((root / "Checks/print.json").read_text())["polar_kg_m2"]
    c = Curve.read(folder / "fan_map.csv", AREA)
    m = Motor()
    rows = []
    caps = []
    for hz in CARRIERS:
        for full in (1200, 2400, 4800):
            scenarios = [m]
            if extra and hz in (HZ[0], 50000, 100000, 200000):
                scenarios += [
                    replace(m, bus_V=12.6),
                    replace(m, inductance_uH=5),
                    replace(m, bus_V=12.6, inductance_uH=5),
                    replace(m, bus_V=10.5),
                ]
            for motor in scenarios:
                group = list(evaluate(c, motor, hz, J, full))
                assert group
                rows += group
                for limit in (0.8, LIMIT, 0.99):
                    top = extrema(group, limit)
                    print(
                        hz,
                        full,
                        motor.bus_V,
                        motor.inductance_uH,
                        limit,
                        round(top["steady_Pa"]) if top else "below map",
                        flush=True,
                    )
                    entry = {"ceiling_rms_A": limit, "resolved": int(top is not None)}
                    if top is None:
                        top = {
                            k: v
                            if k in ("hz", "V", "L_uH", "J_kg_m2", "full_ms")
                            else None
                            for k, v in group[0].items()
                        }
                    caps.append({**entry, **top})
    save(folder / "Electrical/slew_grid.csv", rows)
    save(folder / "Electrical/slew_limits.csv", caps)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--extra", action="store_true")
    study(**vars(ap.parse_args()))
