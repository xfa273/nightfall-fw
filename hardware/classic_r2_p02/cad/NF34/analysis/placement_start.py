"""Period-by-period start comparison for the standard W011 position only.

Insert the direct B result at 55,000 rpm as a separate sensitivity check
without refitting the selection map. Upward duty quantisation is excluded.
The second inertia and bearing drag are hypothetical. Not a speed rating,
firmware change, or command sequence. No hardware access.
"""

import argparse
import json
from dataclasses import replace
from itertools import product
from math import isclose
from pathlib import Path

from axial_drag import WithBearing
from carrier import CARRIERS, select_command, simulate
from contact_gap import data
from electrical import AREA, LIMIT, save
from headroom import envelope
from loaded_drive import caps
from operating import Air, Curve, flow, steady
from ranking import make_curve, moving_table, samples
from start_check import evaluate
from winding import Motor

KEY = "DWP55Gap30B"
SUPPLIES = ((11.1, 20.0), (12.6, 5.0))
FRICTION = (0.0, 0.05)
SCALE = (1.0, 1.25)


class Loaded(WithBearing):
    def speed_at(self, pa):
        return self.base.speed_at(pa)


def insert(base, point):
    if not (
        point.rpm == 55000
        and isclose(base.area, AREA)
        and abs(point.q - flow(AREA, point.pa)) < 0.005
        and base.speeds[0] < point.rpm < base.speeds[-1]
    ):
        raise ValueError("Check the prescribed flow, speed and skirt")
    c = Curve([*base.knots, point], base.area)
    if any(a.thrust > b.thrust for a, b in zip(c.knots, c.knots[1:])):
        raise ValueError("Non-monotone thrust")
    return c


def inputs(root):
    folder = root / "Moving"
    table = moving_table(root)
    rotor = json.loads((root / "Comparison/Rotors/W011.json").read_text())
    if rotor["design"] != "W011" or rotor["nominal_bore_mm"] != 0.97:
        raise ValueError("Wrong inertia")
    c = make_curve(samples(table, "W011"), AREA)
    (source,) = [r for r in data(folder / "transient.csv") if r["case"] == KEY]
    point = Air.from_csv(source)
    (src,) = [r for r in data(folder / "Placement/direct.csv") if r["case"] == KEY]
    if not (
        float(src["build_gap_mm"]) == 0.30
        and src["stage"] == "B"
        and float(src["torque_mNm"]) == point.torque
        and float(src["thrust_N"]) == point.thrust
        and float(src["pressure_Pa"]) == point.pa
        and src["both_meshes_pass"] == "True"
    ):
        raise ValueError("Wrong direct aerodynamic or structural station")
    groups = {
        102: data(folder / "Families/mounted_nodes.csv"),
        75: data(folder / "Families/mounted_fine_nodes.csv"),
    }
    cap = min(a[0] for a in caps(groups, "W011").values())
    if cap < point.rpm:
        raise ValueError("Direct speed outside the comparison range")
    known = {
        (float(q["hz"]), float(q["V"]), float(q["L_uH"]), float(q["extra_mm"])): q
        for q in data(folder / "Placement/loads.csv")
        if q["case"] == KEY
    }
    return insert(c, point), point, cap, rotor["polar_kg_m2"], known


def trial(c, point, cap, J, known, hz, V, L, extra, scale):
    curve = Loaded(c, extra)
    m = replace(Motor(), bus_V=V, inductance_uH=L)
    eq = steady(curve, m, hz, point.rpm)
    ref = known[hz, V, L, extra]
    if any(
        not isclose(eq[key], float(ref[key]), abs_tol=1e-8)
        for key in ("duty", "rms_A", "mean_A", "peak_A", "copper_W")
    ):
        raise ValueError("Direct load mismatch")
    margin = envelope(m, hz, LIMIT)(curve)
    r = evaluate(curve, J, cap, hz, point.pa, m, scale)
    if r["feedback_status"] == "reached" and (
        margin.high < r["steady_rpm"] or r["feedback_max_bound_A"] > LIMIT + 1e-7
    ):
        raise ArithmeticError("Feedback disagrees with the electrical interval")
    if not 0 <= point.rpm - r["steady_rpm"] < 200:
        raise ArithmeticError("End-point quantisation too coarse")
    result = {
        "case_id": KEY,
        "extra_mm": extra,
        "direct_rms_A": eq["rms_A"],
        "direct_copper_W": eq["copper_W"],
        "drive_low_rpm": margin.low,
        "drive_high_rpm": margin.high,
        "drive_bound": margin.reason,
        **r,
    }
    # The slower fixed slopes cover the nominal rotor and supply only.
    for duration in (2400, 4800):
        label = f"fixed_{duration}ms_"
        base = {
            "max_period_rms_A": None,
            "max_10ms_rms_A": None,
            "periods_over_1A_ms": None,
            "t95_ms": None,
            "copper_to_95_J": None,
        }
        if (V, L) == SUPPLIES[0] and scale == 1:
            target = select_command(curve, m, hz, point.rpm)
            row, _ = simulate(curve, m, hz, target, J, full_ms=duration)
            if not (
                isclose(row["steady_Pa"], r["steady_Pa"], abs_tol=1e-6)
                and row["max_period_rms_A"] >= row["max_10ms_rms_A"] - 1e-7
                and abs(row["electrical_residual_J"])
                < max(1.0e-5, 1.0e-4 * row["bus_J"])
            ):
                raise ArithmeticError("Inconsistent fixed-ramp comparison")
            base = {k: row[k] for k in base}
        result.update({label + k: v for k, v in base.items()})
    return result


def study(root, workers=1):
    if workers < 1:
        raise ValueError("Positive worker count required")
    specs = inputs(root)
    jobs = [
        (*specs, f, v, l, c, j)
        for f, (v, l), c, j in product(CARRIERS, SUPPLIES, FRICTION, SCALE)
    ]
    if workers == 1:
        out = [trial(*args) for args in jobs]
    else:
        from multiprocessing import get_context

        with get_context("spawn").Pool(workers) as pool:
            out = pool.starmap(trial, jobs, chunksize=1)
    save(root / "Moving/Placement/start.csv", out)
    print(
        len(out),
        "starts",
        sum(q["feedback_status"] == "reached" for q in out),
        "reached",
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--workers", type=int, default=1)
    study(**vars(ap.parse_args()))
