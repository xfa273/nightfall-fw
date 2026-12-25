"""Compare pressure limits across a common, finite set of drive and leakage cases.

All rows assume adjustable duty with measured speed and winding RMS. The
intersection is over pressure targets, never over duty commands. Keep
motor constants other than inductance fixed in this family comparison.
The wider motor sensitivity study in corners.py uses a separate population.
"""

import argparse
from dataclasses import replace
from itertools import product
from math import sqrt
from pathlib import Path

from electrical import HZ, LIMIT, save
from operating import best, steady
from ranking import make_curve, moving_table, samples
from selection import FAMILIES, read
from tolerance import INDUCTANCE
from winding import Motor

VOLTAGES = 10.5, 11.1, 12.6
LEAKAGE = 0.2, 0.9, 1.5
FREQUENCIES = HZ[0], 25000.0, 50000.0, 80000.0, 100000.0, 200000.0


def evaluate(
    curves, sigma, hz, bins, nominal=None, voltages=VOLTAGES, coils=INDUCTANCE
):
    """Pressure supremum in each scenario under the winding-current constraint.

    The first achievable drive equilibrium is an asymptotic bound and can
    only be approached from below. Power and temperature ratings are unknown.
    """
    if nominal is None:
        nominal = Motor()
    cases = []
    for voltage, coil, c in product(voltages, coils, curves):
        motor = replace(nominal, bus_V=voltage, inductance_uH=coil)
        try:
            stop = best(c, motor, hz, LIMIT, bins=bins)
        except ValueError as e:
            if "No reachable" not in str(e):
                raise
            stop = None
        cases.append((motor, c, stop))
    for kind, cap in (
        ("rms", None),
        ("fixed_50k", 50000.0),
        ("stress_10MPa", 54000.0 * sqrt(10.0 / sigma)),
    ):
        group = []
        if any(p is None for m, c, p in cases):
            raise ValueError(f"No common pressure band for {hz:g} Hz")
        for m, c, p in cases:
            q = p
            if cap is not None and p["rpm"] > cap:
                q = steady(c, m, hz, cap)
                assert q and q["rms_A"] < LIMIT + 1.0e-7
            group.append(
                {
                    "hz": hz,
                    "screen": kind,
                    "cap_rpm": cap,
                    "voltage_V": m.bus_V,
                    "L_uH": m.inductance_uH,
                    "CdA_mm2": c.area,
                    "active": p["active"] if q is p else kind,
                    "rpm": q["rpm"],
                    "limit_Pa": q["pa"],
                    "duty_fraction": q["duty"],
                    "rms_A": q["rms_A"],
                    "copper_W": q["copper_W"],
                    "shaft_mNm": q["torque"],
                    "mean_A": q["mean_A"],
                    "scaled_MPa": sigma * (q["rpm"] / 54000.0) ** 2,
                }
            )
        limiting = min(group, key=lambda d: d["limit_Pa"])
        target = limiting["limit_Pa"]
        if (
            min(c(c.speeds[-1]).pa for c in curves) < target
            or max(c(c.speeds[0]).pa for c in curves) > target
        ):
            raise ValueError("Pressure outside common CFD support")
        # Verify that the target can be attained in every case, with
        # independently adjusted speed and duty on that case's own load line.
        rpm_by_area = {c.area: c.speed_at(target) for c in curves}
        for row, (m, c, _) in zip(group, cases, strict=True):
            n = rpm_by_area[c.area]
            pt = steady(c, m, hz, n)
            assert pt and abs(pt["pa"] - target) < 1.0e-5
            assert pt["rms_A"] <= LIMIT + 1.0e-6 and n <= row["rpm"] + 1.0e-4
            row.update(
                common_Pa=target,
                rpm_at_common=n,
                rms_A_at_common=pt["rms_A"],
                duty_at_common=pt["duty"],
                copper_W_at_common=pt["copper_W"],
            )
        yield (
            group,
            {
                "hz": hz,
                "screen": kind,
                "cases": len(group),
                "common_Pa": target,
                "best_case_Pa": max(s["limit_Pa"] for s in group),
                "limiting_V": limiting["voltage_V"],
                "limiting_L_uH": limiting["L_uH"],
                "limiting_CdA_mm2": limiting["CdA_mm2"],
                "limiting_rpm": limiting["rpm"],
                "active": limiting["active"],
                "rpm_min": min(rpm_by_area.values()),
                "rpm_max": max(rpm_by_area.values()),
                "max_A_at_common": max(s["rms_A_at_common"] for s in group),
                "max_copper_W_at_common": max(s["copper_W_at_common"] for s in group),
            },
        )


def study(root, codes, moving=True, bins=220):
    table = moving_table(root) if moving else read(root / "transient.csv")
    fields = read(root / "Structure/finite_rotation.csv")
    summary, all_rows = [], []
    out = (root / "Moving" if moving else root) / "Families"
    for code in codes:
        if not code.isalnum():
            raise ValueError(code)
        groups = samples(table, code)
        curves = [make_curve(groups, a) for a in LEAKAGE]
        sigma = float(fields[f"NLAN{code}R54h102n540"]["peak_MPa"])
        for f in FREQUENCIES:
            for records, m in evaluate(curves, sigma, f, bins):
                summary.append({"geometry": code, **m})
                all_rows.extend({"geometry": code, **r} for r in records)
        print(code, len(summary))
    ranks = []
    for f, screen in product(FREQUENCIES, ("rms", "fixed_50k", "stress_10MPa")):
        seq = [v for v in summary if v["hz"] == f and v["screen"] == screen]
        assert len(seq) == len(codes) == len({x["geometry"] for x in seq})
        high = max(s["common_Pa"] for s in seq)
        for k, v in enumerate(sorted(seq, key=lambda s: -s["common_Pa"]), 1):
            ranks.append(
                {"rank": k, "shortfall_pct": 100 * (1 - v["common_Pa"] / high), **v}
            )
    save(out / "common_pressure.csv", ranks)
    save(out / "common_cases.csv", all_rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("--compare", nargs="+", default=FAMILIES)
    ap.add_argument("--mrf", action="store_true")
    ap.add_argument("--bins", type=int, default=220)
    a = ap.parse_args()
    study(a.analysis, a.compare, not a.mrf, a.bins)
