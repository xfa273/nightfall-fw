"""What suction can a rotor produce a specified time after a cold start?

Compare complete, independent maps and inertias. The controller maximizes the
average torque on the periodic winding-RMS constraint at each instantaneous
speed. This is an ideal electrical bound, not a firmware ramp or a rating.
Only rotor inertia is included. Treating air loads and pressure as quasi-steady
and neglecting drivetrain inertia can make the buildup look too fast.
"""

import argparse
import json
import re
from dataclasses import replace
from itertools import product
from math import pi, sqrt
from pathlib import Path

from electrical import AREA, HZ, LIMIT, REFERENCE_PA, save
from operating import best, ramp, steady
from ranking import make_curve, moving_table, samples
from selection import SPEEDS, read
from study import check_candidate
from winding import Motor, under_limit

TIMES = (0.25, 0.50, 0.75, 1.0, 1.5, 2.0, 3.0)
FREQ = (HZ[0], 25000.0, 50000.0, 100000.0, 200000.0)


def schedule(curve, motor, hz, ceiling, inertia, stop, times=TIMES, step=0.0025):
    """Midpoint integration with linear interpolation of a controlled speed stop.

    Pressure below the first resolved RPM is omitted. The time average uses
    zero pressure there, with a separate column for unresolved time. At a
    binding speed ceiling, use the steady holding current for the remaining
    fraction of the step. A natural equilibrium is approached from below.
    """
    if not (
        0 < step <= 0.01
        and 0 < inertia
        and 0 < ceiling
        and curve.speeds[0] <= stop <= curve.speeds[-1]
    ):
        raise ValueError("Bad time, inertia, current, or stop")
    hold = steady(curve, motor, hz, stop)
    if hold is None or hold["rms_A"] > ceiling + 1e-7:
        raise ValueError("Cannot hold requested speed")
    first = curve.speeds[0]
    n = t = work = heat = electrical = unresolved = 0.0

    def rate(speed):
        d = under_limit(motor, hz, speed, ceiling)
        torque = motor.k * (d.mean_A - motor.drag_A) - curve.torque(speed)
        if torque < -1e-7:
            raise ValueError("Cannot cross an inaccessible speed band")
        return max(0.0, torque) * 0.001 * 30 / (pi * inertia), d

    for target in times:
        if target <= t:
            raise ValueError("Increasing sample times required")
        while target - t > 1.0e-11:
            if n >= stop - 1.0e-6:
                dt = target - t
                n = stop
                work += dt * hold["pa"]
                heat += dt * hold["copper_W"]
                electrical += dt * hold["bus_W"]
            else:
                dt = min(step, target - t)
                initial, _ = rate(n)
                if initial > 0:
                    dt = min(dt, 1.1 * (stop - n) / initial)
                mid = min(stop, n + 0.5 * initial * dt)
                gradient, d = rate(mid)
                if gradient == 0 and stop - n > 1.0e-5:
                    raise ArithmeticError("Reduce time step")
                if gradient > 0:
                    dt = min(dt, (stop - n) / gradient)
                new = min(stop, n + dt * gradient)
                if n < first:
                    free = dt if new <= first else dt * (first - n) / (new - n)
                    unresolved += free
                    if new > first:
                        work += (dt - free) * curve(0.5 * (new + first)).pa
                else:
                    work += dt * curve(0.5 * (n + new)).pa
                n = new
                heat += dt * d.copper_W
                electrical += dt * motor.bus_V * d.source_A
            t += dt
        assert heat <= motor.resistance * ceiling**2 * target + 1e-7
        yield {
            "elapsed_s": target,
            "unresolved_s": unresolved,
            "rpm": n,
            "instant_Pa": curve(n).pa if n >= first else None,
            "integrated_Pa_s": work,
            "average_Pa_zero_below_map": work / target,
            "elapsed_rms_A": sqrt(heat / (motor.resistance * target)),
            "copper_J": heat,
            "bus_J": electrical,
        }


def available(data, code):
    """Allow extra high-speed calculations only in complete triplets."""
    groups = {}
    for key in data:
        found = re.fullmatch(r"N" + re.escape(code) + r"([RHZ])(\d+)", key)
        if found:
            groups.setdefault(int(found[2]), set()).add(found[1])
    if not (
        set(SPEEDS) <= groups.keys() and all(v == set("RHZ") for v in groups.values())
    ):
        raise ValueError("Incomplete speed and flow coverage for " + code)
    return tuple(sorted(groups))


def compute(folder, codes, *, bins=300, step=0.0025, mrf=False):
    props = folder / "Comparison/Rotors"
    maps = read(folder / "transient.csv") if mrf else moving_table(folder)
    specs = json.loads((folder / "cases.json").read_text())["flow"]
    fields = read(folder / "Structure/finite_rotation.csv")
    out = (folder if mrf else folder / "Moving") / "Families"
    stops = []
    times = []
    goals = []
    paths = []
    for key in codes:
        if not key.isalnum():
            raise ValueError(key)
        p = json.loads((props / (key + ".json")).read_text())
        if p["design"] != key or p["nominal_bore_mm"] != 0.97:
            raise ValueError("Rotor and CFD mismatch")
        inertia = p["polar_kg_m2"]
        stress = float(fields["NLAN" + key + "R54h102n540"]["peak_MPa"])
        speedset = available(maps, key)
        for n, band in product(speedset, "RHZ"):
            check_candidate(specs[f"N{key}{band}{n}"], p)
        model = samples(maps, key, speedset)
        curve = make_curve(model, AREA)
        primary = {
            "geometry": key,
            "OD_mm": p["diameter_mm"],
            "mass_g": p["mass_g"],
            "rotor_J_kgm2": inertia,
            "map_top_rpm": max(curve.speeds),
            "CdA_mm2": AREA,
        }
        for air in curve.knots:
            paths.append(
                {
                    **primary,
                    "rpm": air.rpm,
                    "pa": air.pa,
                    "q": air.q,
                    "torque": air.torque,
                    "thrust": air.thrust,
                }
            )
        for hz, v, limit in product(FREQ, (10.5, 11.1, 12.6), (0.6, 0.8, LIMIT, 0.99)):
            m = replace(Motor(), bus_V=v)
            try:
                elec = best(curve, m, hz, limit, bins=bins)
            except ValueError as e:
                if "No reachable point" not in str(e):
                    raise
                continue
            for screen, cap in (
                ("electrical", None),
                ("fixed50k", 50000.0),
                ("scaled10MPa", 54000.0 * sqrt(10 / stress)),
            ):
                pt = elec.copy()
                if cap and cap < pt["rpm"]:
                    pt.update(steady(curve, m, hz, cap))
                    pt["active"] = screen
                    pt["cap_rpm"] = cap
                assert pt["rms_A"] <= limit + 1.0e-6
                label = {**primary, "V": v, "screen": screen}
                stops.append(
                    {**label, **pt, "scaled_MPa": stress * (pt["rpm"] / 54000.0) ** 2}
                )
                if v != 11.1 or limit != LIMIT:
                    continue
                context = {
                    **label,
                    "hz": hz,
                    "limit_A": limit,
                    "stop_rpm": pt["rpm"],
                    "stop_Pa": pt["pa"],
                }
                if not mrf:
                    for state in schedule(
                        curve, m, hz, limit, inertia, pt["rpm"], step=step
                    ):
                        times.append({**context, **state})
                if screen != "electrical":
                    continue
                for pa in (REFERENCE_PA, 2000.0, 3000.0, 3500.0, 4000.0):
                    if pa + 0.5 >= pt["pa"]:
                        continue
                    speed = curve.speed_at(pa)
                    arrival = ramp(curve, m, hz, limit, inertia, speed, steps=320)
                    hold = steady(curve, m, hz, speed)
                    assert hold is not None and hold["rms_A"] <= limit + 1.0e-7
                    goals.append(
                        {
                            **context,
                            "target_Pa": pa,
                            "target_rpm": speed,
                            "scaled_MPa": stress * (speed / 54000.0) ** 2,
                            "target_rms_A": hold["rms_A"],
                            "hold_copper_W": hold["copper_W"],
                            "hold_bus_W": hold["bus_W"],
                            "duty": hold["duty"],
                            "ideal_s": arrival["seconds"],
                            "start_copper_J": arrival["copper_J"],
                            "start_bus_J": arrival["bus_J"],
                            "copper_J_through_hold_1s": arrival["copper_J"]
                            + hold["copper_W"],
                            "bus_J_through_hold_1s": arrival["bus_J"] + hold["bus_W"],
                        }
                    )
        print(key, speedset, flush=True)
    save(out / "rotor_curves.csv", paths)
    save(out / "rotor_limits.csv", stops)
    save(out / "rotor_targets.csv", goals)
    if times:
        save(out / "rotor_response.csv", times)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("codes", nargs="+")
    ap.add_argument("--bins", type=int, default=300)
    ap.add_argument("--step", type=float, default=0.0025)
    ap.add_argument("--mrf", action="store_true")
    compute(**vars(ap.parse_args()))
