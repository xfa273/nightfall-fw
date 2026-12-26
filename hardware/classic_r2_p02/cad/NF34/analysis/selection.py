"""Collect pressure and torque knots; compare prototypes under the same drive.

The selected rotor's system curve intersects the specified CdA curve at every speed.
Cross-geometry comparisons use common Q/n, avoiding separate extrapolation
of candidate flow curves. They do not model changes in leakage due to attitude.
The 10 MPa comparison, if requested, scales a reference stress with speed²;
it excludes shaft interference and is not a permissible speed.
"""

import argparse
import csv
import re
from dataclasses import replace
from math import sqrt
from pathlib import Path

from electrical import HZ, save
from operating import Air, Curve, best, steady
from winding import Motor

SPEEDS = 18, 28, 32, 43, 50, 54, 60, 67, 73
FAMILIES = "M150", "M160", "W010", "W011", "W071", "D0T68"
TEST_HZ = HZ[0], 25000.0, 50000.0, 100000.0, 200000.0


def read(path):
    with path.open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    d = {r["case"]: r for r in rows}
    if len(rows) != len(d):
        raise ValueError("Duplicate key")
    return d


def make_map(data, path, code="M150"):
    shape = None
    rows = []
    for speed in SPEEDS:
        for suffix, Q in (("Z", 0.0), ("R", 4.27), ("H", 14.8)):
            k = f"N{code}{suffix}{speed}"
            r = data[k]
            assert int(r["rpm"]) == speed * 1000
            assert abs(float(r["flow_L_min"]) - speed * Q / 54) <= 5.1e-6
            assert r["model"] == "unsteady" and int(r["periodic_multiplier"]) == int(
                r["vanes"]
            )
            profile = tuple(
                round(float(r[x]), 5)
                for x in (
                    "vanes",
                    "blade_height_mm",
                    "disc_radius_mm",
                    "root_mm",
                    "tip_radius_mm",
                    "lean_deg",
                )
            )
            if not shape:
                shape = profile
                if code == "M150":
                    assert shape == (14, 0.75, 16.55, 4.85, 15.9, 14)
            if shape != profile:
                raise ValueError(f"{k} has different geometry from {code}")
            rows.append(
                {
                    a: r[a]
                    for a in [
                        "case",
                        "rpm",
                        "flow_L_min",
                        "suction_Pa",
                        "torque_mNm",
                        "axial_N",
                        "max_Co",
                        "last_rev_change_Pa",
                        "last_rev_change_mW",
                    ]
                }
            )
    save(path, rows)
    for area in (0.0, 0.2, 0.9, 1.5, 2.5):
        c = Curve.read(path, area)
        assert len(c.knots) == len(SPEEDS)


class FixedRatio(Curve):
    """Interpolate the nominal Q/n family independently of leakage."""

    def __init__(self, points):
        super().__init__(points, 0.0)
        assert all(abs(p.q - 4.27 * p.rpm / 54000.0) <= 5.1e-6 for p in points)

    def __call__(self, rpm):
        return replace(super().__call__(rpm), q=4.27 * rpm / 54000.0)


def compare(data, fields, output, families=FAMILIES):
    points = []
    limits = []
    motor = Motor()
    for k in families:
        curve = FixedRatio(
            [
                Air.from_csv(r)
                for name, r in data.items()
                if re.fullmatch(f"N{k}R[0-9]+", name)
            ]
        )
        if curve.speeds[0] > 32000 or curve.speeds[-1] < 73000:
            raise ValueError(k + " needs at least 32k and 73k endpoints")
        # Uniform mesh size among finalists. Use a field reloaded with
        # the terminal pressure of each candidate at the same Q/n.
        spin = f"NLAN{k}R54h102n540"
        s = fields[spin]
        sigma = float(s["peak_MPa"])
        assert int(s["rpm"]) == 54000 and float(s["interference_diametral_um"]) == 0
        for hz in TEST_HZ:
            for n in (32000, 50000, 54000, 60000, 67000):
                p = steady(curve, motor, hz, n)
                if p:
                    p.pop("effective_mm2")
                    points.append(
                        {"geometry": k, "stress_case": spin, "peak_54k_MPa": sigma, **p}
                    )
            for rms in (0.85, 0.90, 0.95, 0.99):
                for stress_limit in (None, 10.0):
                    bound = 54000 * sqrt(stress_limit / sigma) if stress_limit else None
                    try:
                        v = best(curve, motor, hz, rms, bound, bins=200)
                    except ValueError as e:
                        if "No reachable" not in str(e):
                            raise
                        continue
                    v.pop("effective_mm2")
                    if v["active"] == "rpm":
                        v["active"] = "stress_screen"
                    limits.append(
                        {
                            "geometry": k,
                            "screen_MPa": stress_limit,
                            "stress_case": spin,
                            "peak_54k_MPa": sigma,
                            "peak_scaled_MPa": sigma * (v["rpm"] / 54000) ** 2,
                            **v,
                        }
                    )
    save(output / "candidate_at_speed.csv", points)
    save(output / "candidate_limits.csv", limits)
    return limits


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("--only-map", action="store_true")
    ap.add_argument("--primary", default="M150")
    ap.add_argument("--compare", nargs="+", default=FAMILIES)
    args = ap.parse_args()
    folder = args.analysis
    data = read(folder / "transient.csv")
    make_map(data, folder / "fan_map.csv", args.primary)
    if not args.only_map:
        compare(
            data, read(folder / "Structure/finite_rotation.csv"), folder, args.compare
        )
