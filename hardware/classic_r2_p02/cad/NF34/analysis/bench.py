"""Reduce an existing synchronized, steady bench recording without device access.

Use fan-branch SUPPLY current with branch supply voltage. Motor current in
the freewheel path is a separate measurement. Pressure columns use positive
suction magnitudes. The optional load is the change from the fan-off baseline.
"""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

REQUIRED = ("time_s", "fan_bus_V", "fan_bus_A", "rpm")
PORTS = ("dp_front_Pa", "dp_right_Pa", "dp_rear_Pa", "dp_left_Pa")
OPTIONAL = ("motor_A", "load_change_gf")


def winding_rms(t, i):
    """Integrate the square of piecewise-linear current, including end fractions."""
    a, b = i[:-1], i[1:]
    return float(
        np.sqrt(np.dot(np.diff(t), a * a + a * b + b * b) / (3 * (t[-1] - t[0])))
    )


def reduce_recording(path, start=None, end=None):
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        fields = reader.fieldnames or []
        ports = [k for k in PORTS if k in fields]
        if not set(REQUIRED).issubset(fields) or not ports:
            raise ValueError(
                "Need time, supply voltage/current, rpm and at least one dp_*_Pa column."
            )
        if len(fields) != len(set(fields)):
            raise ValueError("Duplicate column names.")
        rows = list(reader)
    if len(rows) < 2 or any(None in r or None in r.values() for r in rows):
        raise ValueError("Missing samples or inconsistent column count.")
    used = [
        k
        for k in (*REQUIRED, *PORTS, *OPTIONAL)
        if k in fields and any(r[k].strip() for r in rows)
    ]
    ports = [k for k in PORTS if k in used]
    if not set(REQUIRED).issubset(used) or not ports:
        raise ValueError("Required signals cannot be empty.")
    raw = {k: np.array([float(r[k]) for r in rows]) for k in used}
    if any(not np.isfinite(v).all() for v in raw.values()) or np.any(
        np.diff(raw["time_s"]) <= 0
    ):
        raise ValueError("Use finite samples with strictly increasing timestamps.")
    idx = (raw["time_s"] >= (-np.inf if start is None else start)) & (
        raw["time_s"] <= (np.inf if end is None else end)
    )
    a = {k: v[idx] for k, v in raw.items()}
    t = a["time_s"]
    if t.size < 2:
        raise ValueError("Choose an interval containing at least two samples.")

    def mean(v):
        return float(np.trapezoid(v, t) / (t[-1] - t[0]))

    def sd(v):
        return float(np.sqrt(mean((v - mean(v)) ** 2)))

    p = a["fan_bus_V"] * a["fan_bus_A"]
    dp = np.stack([a[k] for k in ports]).mean(0)
    pressure, power = mean(dp), mean(p)
    if min(pressure, power) <= 0:
        raise ValueError(
            "Compare steady suction with positive mean pressure difference and input power."
        )
    result = {
        "samples": int(t.size),
        "first_s": float(t[0]),
        "last_s": float(t[-1]),
        "largest_step_s": float(np.diff(t).max()),
        "ports": {k: mean(a[k]) for k in ports},
        "mean_rpm": mean(a["rpm"]),
        "sd_rpm": sd(a["rpm"]),
        "mean_suction_Pa": pressure,
        "sd_suction_Pa": sd(dp),
        "fan_supply_mean_W": power,
        "interval_energy_J": mean(p) * float(t[-1] - t[0]),
        "Pa_per_input_W": pressure / power,
    }
    if "motor_A" in a:
        result["motor_rms_A"] = winding_rms(t, a["motor_A"])
        result["motor_mean_A"] = mean(a["motor_A"])
        result["motor_peak_sample_A"] = float(np.abs(a["motor_A"]).max())
    if "load_change_gf" in a:
        gain = mean(a["load_change_gf"])
        result["measured_change_gf"] = gain
        if gain > 0:
            result["gf_per_input_W"] = gain / power
            result["inferred_effective_area_cm2"] = 98.0665 * gain / pressure
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("file", type=Path, nargs="?")
    ap.add_argument("--header", action="store_true", help="Print column names only")
    ap.add_argument("--start", type=float, help="First time to include (s)")
    ap.add_argument("--end", type=float, help="Last time to include (s)")
    args = ap.parse_args()
    if args.header:
        print(",".join((*REQUIRED, *PORTS, *OPTIONAL)))
    elif args.file:
        print(
            json.dumps(
                reduce_recording(args.file, args.start, args.end),
                indent=2,
                allow_nan=False,
            )
        )
    else:
        ap.error("Provide an input CSV file, or request --header.")
