"""Merge per-turn audits, retaining repeatable torque and through-flow checks."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np
from electrical import save

WALL = ("shaft_mNm", "receiver_mNm", "suction_Pa")
BOUNDARY = ("inlet_flux_mNm", "outlet_flux_mNm", "inlet_L_min", "outlet_L_min")
RING = ("out_L_min", "return_L_min", "net_L_min", "specified_L_min")


def read(file):
    with file.open(encoding="utf-8-sig") as stream:
        return list(csv.DictReader(stream))


def values(rows, field):
    return np.asarray([float(v[field]) for v in rows])


def check_samples(rows, count):
    if len(rows) != count or not np.allclose(
        values(rows, "fraction"), np.arange(1, count + 1) / count, rtol=0, atol=1e-6
    ):
        raise ValueError("Incomplete revolution")


def means(rows, columns):
    return {k: values(rows, k).mean() for k in columns}


def ring_summary(rows, count):
    groups = defaultdict(list)
    for r in rows:
        groups[float(r["r_mm"])].append(r)
    for radius in sorted(groups):
        group = groups[radius]
        check_samples(group, count)
        a, b, c, d = (values(group, k) for k in RING)
        if (
            min(a.min(), b.min()) < -1e-10
            or not np.allclose(a - b, c, atol=1e-8, rtol=0)
            or not np.allclose(d, d[0], atol=1e-8, rtol=0)
        ):
            raise ValueError("Inconsistent inward and outward fluxes")
        yield {
            "r_mm": radius,
            **means(group, RING),
            "max_abs_difference_L_min": max(abs(c - d)),
            "std_return_L_min": b.std(),
        }


def audit(row, h):
    n = int(row["samples"])
    check_samples(h, n)
    # Wall terms use every time step. The history file is subsampled.
    for k in BOUNDARY:
        if not np.isclose(float(row[k]), values(h, k).mean(), atol=2e-8, rtol=0):
            raise ValueError("Opening data mismatch")
    expected = float(row["shaft_mNm"]) - sum(
        float(row[k])
        for k in ("receiver_mNm", "inlet_flux_mNm", "outlet_flux_mNm", "storage_mNm")
    )
    if (
        abs(expected - float(row["residual_mNm"])) > 1e-8
        or abs(100 * expected / float(row["shaft_mNm"]) - float(row["residual_pct"]))
        > 1e-7
    ):
        raise ValueError("Torque closure mismatch")
    return {
        **row,
        **{f"sampled_{k}": v for k, v in means(h, WALL).items()},
        "rms_fluctuation_mNm": values(h, "shaft_mNm").std(),
    }


def combine(out, folders):
    balance, history, rings, axial, loads = [], [], [], [], []
    seen = set()
    for folder in folders:
        series = defaultdict(list)
        for row in read(folder / "turn_history.csv"):
            series[row["case"]].append(row)
        for row in read(folder / "turn_balance.csv"):
            case = row["case"]
            if case in seen or case != Path(case).name:
                raise ValueError(f"Invalid or duplicate case {case}")
            seen.add(case)
            h = series.pop(case)
            balance.append(audit(row, h))
            history.extend(h)
            if not (folder / case).is_dir():
                continue
            n = int(row["samples"])
            f = read(folder / case / "flux.csv")
            r = read(folder / case / "axial.csv")
            g = read(folder / case / "load.csv")
            check_samples(r, n)
            total = values(g, "axial_N").sum()
            if abs(total - values(r, "pressure_force_N").mean()) > 1e-7:
                raise ValueError(f"Non-conservative pressure field {case}")
            axial.append(
                {
                    "case": case,
                    **means(r, ("pressure_force_N", "viscous_force_N", "underside_Pa")),
                    "radial_sum_N": total,
                }
            )
            for record in ring_summary(f, n):
                rings.append({"case": case, **record})
            for record in g:
                loads.append({"case": case, **record})
            for name, records in (("flux", f), ("axial", r), ("load", g)):
                save(out / case / (name + ".csv"), records)
        if series:
            raise ValueError("Unmatched time history")
    for name, rows in (
        ("turn_balance", balance),
        ("turn_history", history),
        ("radial_flow", rings),
        ("axial", axial),
        ("radial_load", loads),
    ):
        if rows:
            save(out / (name + ".csv"), rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument("folders", type=Path, nargs="+")
    combine(**vars(ap.parse_args()))
