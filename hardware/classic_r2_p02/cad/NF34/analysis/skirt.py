"""Test setpoints outside the flow map and bracket pressure-dependent leakage.

The validation runs prescribe the flow predicted at a speed and leakage.
They do not impose a second pressure condition. The extra solutions are not
used as interpolation knots. No leakage coefficient is inferred from the
earlier vehicle's informal lifting test.
"""

import argparse
import csv
import json
import re
from dataclasses import replace
from math import isclose
from pathlib import Path

from electrical import HZ, LIMIT, REFERENCE_PA, save
from operating import Air, Curve, best, flow, steady
from ranking import moving_table
from study import check_candidate
from winding import Motor, at_speed


def demand(area, exponent, pa):
    if not 0.5 <= exponent <= 1 or area < 0 or pa < 0:
        raise ValueError("Check reference leakage, pressure and exponent")
    return flow(area, REFERENCE_PA) * (pa / REFERENCE_PA) ** exponent


def intersect(series, area, exponent):
    if len(series) < 2 or series[0].q != 0 or series[0].pa <= 0:
        raise ValueError("An initial shut-off sample is required")
    if not area:
        demand(area, exponent, series[0].pa)
        return series[0]
    points = []
    for pt in series:
        if pt.rpm != series[0].rpm or pt.pa <= 0:
            raise ValueError("A family at one speed with positive pressure is required")
        points.append(pt.q / demand(area, exponent, pt.pa))
    if any(
        y <= x or b.q <= a.q
        for x, y, a, b in zip(
            points[:-1], points[1:], series[:-1], series[1:], strict=True
        )
    ):
        raise ValueError("Nonmonotone flow to leakage ratio")
    if points[-1] < 1 - 1e-10:
        raise ValueError("The leakage curve lies outside the computed flow range")
    for j in range(1, len(series)):
        if points[j] < 1 - 1e-10:
            continue
        a, b = series[j - 1 : j + 1]
        lo, hi = 0.0, 1.0
        for _ in range(45):
            v = (lo + hi) * 0.5
            q = a.q + v * (b.q - a.q)
            pa = a.pa + v * (b.pa - a.pa)
            if q < demand(area, exponent, pa):
                lo = v
            else:
                hi = v
        return Air(
            a.rpm,
            q,
            pa,
            a.torque + v * (b.torque - a.torque),
            a.thrust + v * (b.thrust - a.thrust),
        )
    raise RuntimeError("Could not locate the bounded operating point")


class Skirt(Curve):
    """At the 400 gf reference only, area is the equivalent orifice Cd*A."""

    def __init__(self, families, area, exponent):
        self.exponent = exponent
        super().__init__([intersect(g, area, exponent) for g in families], area)

    def __call__(self, rpm):
        p = super().__call__(rpm)
        return replace(p, q=demand(self.area, self.exponent, p.pa))


def families(path):
    groups = {}
    with path.open(encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            p = Air.from_csv(row)
            groups.setdefault(p.rpm, []).append(p)
    return [sorted(g, key=lambda t: t.q) for g in groups.values()]


def sensitivities(path):
    motor = Motor()
    data = families(path)
    for area in (0.0, 0.2, 0.45, 0.9):
        for exponent in (0.5, 0.75, 1.0):
            c = Skirt(data, area, exponent)
            for hz in (HZ[0], 20000, 50000, 100000, 200000):
                maximum = best(c, motor, hz, LIMIT, bins=600)
                for tag, rpm in [
                    ("reference", c.speed_at(REFERENCE_PA)),
                    ("50k", 50000),
                    ("3kPa", c.speed_at(3000)),
                    ("54k", 54000),
                    ("drive", maximum["rpm"]),
                ]:
                    v = steady(c, motor, hz, rpm)
                    if not v:
                        raise ValueError("The nominal supply cannot support this point")
                    v.pop("effective_mm2")
                    yield {
                        "criterion": tag,
                        "reference_CdA_mm2": area,
                        "reference_Pa": REFERENCE_PA,
                        "pressure_exponent": exponent,
                        "effective_CdA_here_mm2": v["q"] / flow(1, v["pa"]),
                        "limit_A": LIMIT,
                        "drive_rpm": maximum["rpm"],
                        "drive_active": maximum["active"],
                        "in_drive_envelope": int(rpm <= maximum["rpm"] + 1e-5),
                        **v,
                    }


def crosscheck(pred, actual, area):
    if (
        pred.rpm != actual.rpm
        or not isclose(pred.q, actual.q, abs_tol=5.01e-6)
        or min(pred.pa, actual.pa, pred.torque, actual.torque) <= 0
    ):
        raise ValueError("Check the independent speed and flow setpoint")
    if not isclose(pred.q, flow(area, pred.pa), abs_tol=1e-7):
        raise ValueError("Predicted flow and effective leakage disagree")
    row = {
        "CdA_mm2": area,
        "rpm": pred.rpm,
        "Q_pred_L_min": pred.q,
        "Q_imposed_L_min": actual.q,
        "Q_residual_L_min": actual.q - flow(area, actual.pa),
    }
    for key, attr in (("Pa", "pa"), ("mNm", "torque"), ("N", "thrust")):
        x, y = getattr(pred, attr), getattr(actual, attr)
        row["pred_" + key] = x
        row["check_" + key] = y
        row["change_" + key + "_pct"] = 100 * (y / x - 1)
    motor = Motor()
    for hz in (HZ[0], 50000, 100000):
        label = str(round(hz))
        a, b = (at_speed(motor, hz, p.rpm, p.torque) for p in (pred, actual))
        row["pred_rms_A_" + label] = a.rms_A if a else None
        row["check_rms_A_" + label] = b.rms_A if b else None
        row["change_rms_A_" + label] = (b.rms_A - a.rms_A) if a and b else None
    return row


def inspect(package, strict=False):
    a = package / "Analysis"
    other = a / "Comparison/NF34P"
    grids = {"C140": a, "M150": other}
    meta = {
        k: json.loads(
            (
                package / "Checks/print.json" if k == "C140" else folder / "print.json"
            ).read_text()
        )
        for k, folder in grids.items()
    }
    data = moving_table(a)
    specs = json.loads((a / "cases.json").read_text())["flow"]
    rows = []
    for name in sorted(data):
        m = re.fullmatch(r"Extra(C140|M150)N(\d+)A(\d+)", name)
        if not m:
            continue
        k, rpm, area = m[1], int(m[2]), int(m[3]) / 100.0
        check_candidate(specs[name], meta[k])
        predicted = Curve.read(grids[k] / "Moving/fan_map.csv", area)(rpm)
        actual = Air.from_csv(data[name])
        rows.append(
            {
                "geometry": k,
                "case": data[name]["case"],
                **crosscheck(predicted, actual, area),
            }
        )
    if strict and not (
        sum(r["geometry"] == "C140" for r in rows) == 23
        and sum(r["geometry"] == "M150" for r in rows) == 4
    ):
        raise ValueError("Missing additional flow simulations")
    dest = a / "Moving" / "Electrical"
    if rows:
        save(dest / "independent_flow.csv", rows)
    results = [
        {"geometry": k, **x}
        for k, base in grids.items()
        for x in sensitivities(base / "Moving/fan_map.csv")
    ]
    save(dest / "skirt_law.csv", results)
    print(f"{len(rows)} prescribed-flow checks and {len(results)} leakage cases")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("package", type=Path)
    ap.add_argument("--strict", action="store_true")
    inspect(**vars(ap.parse_args()))
