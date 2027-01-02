"""Finite scenario envelope of winding current at fixed speed and PWM edge estimates.

This is a sensitivity study, not a probability or a worst-case bound. The
assumed speed is maintained by changing the duty independently in each case.
Edge times are scenarios, not a model of the MCU driver. No hardware access.
"""

import argparse
from dataclasses import replace
from itertools import product
from pathlib import Path

from electrical import AREA, HZ, LIMIT, save, scenario
from operating import Curve, steady
from winding import Motor, cycle, under_limit

INDUCTANCE = (5.0, 10.0, 20.0, 50.0)
SPEEDS = (32000, 43000, 50000, 54000)


def combinations():
    m = Motor()
    for k, r, loss, v, brush, area in product(
        (m.k * 0.85, m.k, m.k * 1.15),
        (3.0, 4.1),
        (0.030, 0.120),
        (10.5, 11.1, 12.6),
        (0.0, 0.25),
        (0.2, 0.9, 1.5),
    ):
        yield (
            replace(m, k=k, resistance=r, drag_A=loss, bus_V=v, brush_V=brush),
            area,
        )


def edges(pt, transition_us):
    """First-order clamped-inductive overlap during two equal drain slews.

    Use the valley and peak currents separately. Ig * t = Qgd is only
    illustrative: the datasheet charge was measured at another load and Vgs.
    Excludes reverse recovery, parasitic capacitance and plateau variation.
    Does not feed back into motor current or duty.
    """
    freq = pt["hz"]
    edge = transition_us * 1e-6
    overlap = (
        0.5 * (pt["V"] + pt["diode_V"]) * (pt["valley_A"] + pt["peak_A"]) * edge * freq
    )
    return {
        "rpm": pt["rpm"],
        "L_uH": pt["L_uH"],
        "V": pt["V"],
        "hz": freq,
        "duty": pt["duty"],
        "each_transition_us": transition_us,
        "both_edges_pct_period": 200 * edge * freq,
        "Qgd_2p4nC_div_t_mA": 2.4 / transition_us,
        "valley_A": pt["valley_A"],
        "peak_A": pt["peak_A"],
        "ideal_rms_A": pt["rms_A"],
        "copper_W": pt["copper_W"],
        "switch_conduction_W": pt["switch_W"],
        "diode_W": pt["diode_W"],
        "estimated_edge_W": overlap,
        "ideal_bus_W": pt["bus_W"],
        "ideal_plus_edge_W": pt["bus_W"] + overlap,
    }


def stationary():
    """What a nominal feedback controller would ask for at zero speed.

    At zero speed the BEMF is zero. These are periodic calculations at
    blocked rotor; not permission to perform a stall test. The comparison
    deliberately includes a small diode drop and low winding resistance.
    """
    nominal = Motor()
    alt = replace(nominal, inductance_uH=5, resistance=3.0, bus_V=12.6, diode_V=0.25)
    for hz in HZ:
        for limit in (0.7, 0.85, LIMIT):
            ref = under_limit(nominal, hz, 0, limit)
            other = under_limit(alt, hz, 0, limit)
            missed = cycle(alt, 0, hz, ref.duty)
            yield {
                "hz": hz,
                "rms_limit_A": limit,
                "nominal_duty": ref.duty,
                "nominal_peak_A": ref.peak_A,
                **{"changed_" + k: v for k, v in scenario(alt).items()},
                "changed_rms_at_nominal_duty_A": missed.rms_A,
                "changed_peak_at_nominal_duty_A": missed.peak_A,
                "changed_duty_at_limit": other.duty,
                "changed_mean_at_limit_A": other.mean_A,
                "changed_peak_at_limit_A": other.peak_A,
            }


def envelope(map_csv, folder):
    combos = list(combinations())
    curves = {area: Curve.read(map_csv, area) for area in (0.20, AREA, 1.50)}
    lines, bounds, slews = [], [], []
    for n, hz in product(SPEEDS, HZ):
        cases = []
        for L in INDUCTANCE:
            m = replace(Motor(), inductance_uH=L)
            nominal = {**scenario(m), **steady(curves[AREA], m, hz, n)}
            for t in (0.10, 0.30, 0.60):
                slews.append(edges(nominal, t))
            for mm, area in combos:
                motor = replace(mm, inductance_uH=L)
                pt = steady(curves[area], motor, hz, n)
                if pt is not None:
                    cases.append({**scenario(motor), **pt})
        low = min(cases, key=lambda r: r["rms_A"])
        high = max(cases, key=lambda r: r["rms_A"])
        peak = max(cases, key=lambda r: r["peak_A"])
        heat = max(cases, key=lambda r: r["copper_W"])
        for k, row in [
            ("lowest_rms", low),
            ("highest_rms", high),
            ("highest_peak", peak),
            ("highest_copper", heat),
        ]:
            bounds.append({"reason": k, **row})
        lines.append(
            {
                "rpm": n,
                "hz": hz,
                "tested": len(combos) * len(INDUCTANCE),
                "voltage_insufficient": len(combos) * len(INDUCTANCE) - len(cases),
                "above_0p95_A": sum(row["rms_A"] > LIMIT for row in cases),
                "at_least_1_A": sum(row["rms_A"] >= 1 for row in cases),
                "lowest_rms_A": low["rms_A"],
                "highest_rms_A": high["rms_A"],
                "highest_peak_A": peak["peak_A"],
                "highest_copper_W": heat["copper_W"],
            }
        )
    save(folder / "corner_summary.csv", lines)
    save(folder / "corner_details.csv", bounds)
    save(folder / "edge_cost.csv", slews)
    save(folder / "start_sensitivity.csv", list(stationary()))
    return lines


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("map", type=Path)
    ap.add_argument("folder", type=Path)
    a = ap.parse_args()
    envelope(a.map, a.folder)
