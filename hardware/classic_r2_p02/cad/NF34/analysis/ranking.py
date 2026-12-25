"""Compare rotor families on matching leakage laws and heating constraints.

All curves are piecewise interpolations of individual CFD solutions. Do not
reuse a pressure or torque multiplier from the preferred rotor for another.
The stress screen is an independent sensitivity comparison. No material limit,
safe operating speed or measured motor rating is inferred from it.
"""

import argparse
import json
import re
from itertools import product
from math import sqrt
from pathlib import Path

from electrical import LIMIT, REFERENCE_PA, save
from operating import Air, Curve, best, steady, system_point
from selection import FAMILIES, SPEEDS, TEST_HZ, read
from winding import Motor

AREAS = (0.0, 0.2, 0.9, 1.5, 2.5)
TARGETS = (REFERENCE_PA, 2000.0, 2500.0, 3000.0, 3500.0, 4000.0)
LIMITS = (0.60, 0.80, 0.90, LIMIT, 0.99)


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


def samples(data, code, speeds=None):
    if speeds is None:
        speeds = available(data, code)
    groups = []
    for n in speeds:
        series = []
        for band, q in (("Z", 0.0), ("R", 4.27), ("H", 14.8)):
            case = f"N{code}{band}{n}"
            row = data[case]
            point = Air.from_csv(row)
            if point.rpm != 1000 * n or abs(point.q - q * n / 54) > 5.1e-6:
                raise ValueError(f"Check flow and speed of {case}")
            if int(row["periodic_multiplier"]) != int(row["vanes"]):
                raise ValueError(f"Expected a periodic run for {case}")
            series.append(point)
        groups.append(series)
    return groups


def make_curve(groups, area):
    return Curve([system_point(s, area) for s in groups], area)


def screening(curve, m, hz, limit, sigma, bins=220):
    # A mechanical cap below the first RMS/voltage equilibrium must be
    # reachable along the entire run-up. No search beyond that equilibrium.
    unconstrained = best(curve, m, hz, limit, bins=bins)
    for screen in (None, 8.0, 10.0, 12.0):
        pt = unconstrained.copy()
        if screen is not None:
            cap = min(curve.speeds[-1], 54000 * sqrt(screen / sigma))
            pt["cap_rpm"] = cap
            if cap < pt["rpm"]:
                pt.update(steady(curve, m, hz, cap))
                pt["active"] = "stress_screen"
        assert pt["rms_A"] <= limit + 1e-7
        estimated = sigma * (pt["rpm"] / 54000) ** 2
        if screen:
            assert estimated <= screen + 1e-7
        yield {
            "screen_MPa": screen,
            "scaled_MPa": estimated,
            **pt,
        }


def pressure_targets(curve, motor, hz, sigma):
    for target in TARGETS:
        if not curve.knots[0].pa <= target <= curve.knots[-1].pa:
            continue
        n = curve.speed_at(target)
        op = steady(curve, motor, hz, n)
        if op is None:
            continue
        assert abs(target - op["pa"]) <= 1e-5
        yield {
            "target_Pa": target,
            "scaled_MPa": sigma * (n / 54000) ** 2,
            **op,
        }


def moving_table(analysis):
    """Join the terminal moving solution to each MRF geometry and speed."""
    case = json.loads((analysis / "cases.json").read_text())["moving"]
    rows = read(analysis / "Moving/transient.csv")
    by_source = {}
    for k, r in rows.items():
        source = case[k]["source"]
        if (
            r["zone"] != "rotating_grid"
            or case[k]["spr"] != 1260
            or case[k]["time_scheme"] != "backward"
            or case[k]["revs"] != 4
        ):
            continue
        if source in by_source:
            raise ValueError(f"More than one baseline continuation from {source}")
        by_source[source] = r
    return by_source


def save_motion_map(analysis, table, speeds=SPEEDS, code="M150"):
    samples(table, code, speeds)
    matrix = []
    for n in speeds:
        for flow in ("Z", "R", "H"):
            ref = f"N{code}{flow}{n}"
            r = table[ref]
            matrix.append(
                {
                    "source": ref,
                    **{
                        k: r[k]
                        for k in (
                            "case",
                            "rpm",
                            "flow_L_min",
                            "suction_Pa",
                            "torque_mNm",
                            "axial_N",
                            "max_Co",
                            "last_rev_change_Pa",
                            "last_rev_change_mW",
                        )
                    },
                }
            )
    save(analysis / "Moving/fan_map.csv", matrix)


def compare(
    analysis, codes=FAMILIES, speeds=None, bins=220, moving=False, primary="M150"
):
    if len(set(codes)) != len(codes) or primary not in codes:
        raise ValueError("Specify distinct candidates including the primary rotor")
    if moving:
        table = moving_table(analysis)
        save_motion_map(analysis, table, SPEEDS if speeds is None else speeds, primary)
    else:
        table = read(analysis / "transient.csv")
    fields = read(analysis / "Structure/finite_rotation.csv")
    limits = []
    fixed = []
    records = []
    motor = Motor()
    for code in codes:
        s = fields[f"NLAN{code}R54h102n540"]
        assert float(s["interference_diametral_um"]) == 0 and int(s["rpm"]) == 54000
        sigma = float(s["peak_MPa"])
        groups = samples(table, code, speeds)
        common = {
            "geometry": code,
            "peak_54k_MPa": sigma,
            "map_top_rpm": groups[-1][0].rpm,
        }
        for area in AREAS:
            c = make_curve(groups, area)
            for p in c.knots:
                records.append(
                    {
                        **common,
                        "effective_mm2": area,
                        "rpm": p.rpm,
                        "flow_L_min": p.q,
                        "suction_Pa": p.pa,
                        "torque_mNm": p.torque,
                        "axial_N": -p.thrust,
                    }
                )
            for hz in TEST_HZ:
                fixed.extend(
                    {**common, **op} for op in pressure_targets(c, motor, hz, sigma)
                )
                for limit in LIMITS:
                    try:
                        for pt in screening(c, motor, hz, limit, sigma, bins):
                            limits.append({**common, **pt})
                    except ValueError as e:
                        if "No reachable point" not in str(e):
                            raise
        print(f"{code}: {len(groups)} speeds, {len(AREAS)} leakage curves", flush=True)
    folder = (analysis / "Moving" if moving else analysis) / "Families"
    save(folder / "system_curves.csv", records)
    save(folder / "same_pressure.csv", fixed)
    save(folder / "limits.csv", limits)
    ranking = []
    for area, hz, limit, bound in product(
        AREAS, TEST_HZ, LIMITS, (None, 8.0, 10.0, 12.0)
    ):
        valid = [
            x
            for x in limits
            if (x["effective_mm2"], x["hz"], x["limit_A"], x["screen_MPa"])
            == (area, hz, limit, bound)
        ]
        if not valid:
            continue
        peak = max(x["pa"] for x in valid)
        for place, result in enumerate(sorted(valid, key=lambda x: -x["pa"]), 1):
            ranking.append(
                {
                    "rank": place,
                    "compared": len(valid),
                    "shortfall_pct": 100 * (1 - result["pa"] / peak),
                    **result,
                }
            )
    assert len(ranking) == len(limits)
    save(folder / "rank.csv", ranking)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("--moving", action="store_true")
    ap.add_argument("--bins", type=int, default=220)
    ap.add_argument("--primary", default="M150")
    ap.add_argument("--compare", nargs="+", default=FAMILIES)
    a = ap.parse_args()
    compare(
        a.analysis, codes=a.compare, bins=a.bins, moving=a.moving, primary=a.primary
    )
