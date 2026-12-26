"""Summarize complete NF34 MRF runs. No global pressure multiplier beyond air density."""

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np


def net_flow(d, repeat):
    """Independent last-field check, signed flux positive out of the domain."""
    saved = max(
        (p for p in d.iterdir() if p.is_dir() and re.fullmatch(r"[.0-9]+", p.name)),
        key=lambda p: float(p.name),
    )
    phi = (saved / "phi").read_text()

    def patch(name):
        block = re.search(
            r"\n    " + name + r"\n    \{(.*?)\n    \}", phi, re.DOTALL
        ).group(1)
        if "nonuniform" in block:
            return (
                np.fromstring(block.split("\n(\n")[1].split("\n)")[0], sep=" ")
                * 60000
                * repeat
            )
        if "uniform 0;" in block:
            return np.zeros(1)
        raise ValueError("Unexpected flux format: " + name)

    inlet, outlet = patch("inlet"), patch("outlet")
    return -inlet.sum(), outlet.sum(), -outlet[outlet < 0].sum()


def result(d):
    c = json.loads((d / "conditions.json").read_text())
    unsteady = "unsteady" in c
    folder = d / "postProcessing"
    p = np.loadtxt(folder / "pressure/0/surfaceFieldValue.dat", ndmin=2)
    f = np.loadtxt(folder / "torque/0/force.dat", ndmin=2)
    m = np.loadtxt(folder / "torque/0/moment.dat", ndmin=2)
    end = c["dt"] * c["unsteady"] if unsteady else c["steps"]
    if (
        not np.isclose(p[-1, 0], end)
        or not np.array_equal(f[:, 0], p[:, 0])
        or not np.array_equal(m[:, 0], p[:, 0])
    ):
        raise ValueError(f"{d}: time series incomplete")
    samples = np.arange(1, len(p) + 1) * (5 * c["dt"] if unsteady else 10)
    if not np.allclose(samples, p[:, 0], rtol=6e-6, atol=1e-10):
        raise ValueError(f"{d}: nonuniform or missing outputs")
    count = int(np.load(d / "grid.npz")["ids"].max()) + 1
    # Keep the last 2 mechanical revolutions or the final 250 steady iterations.
    start = end - 120 / c["rpm"] if unsteady else end - 250
    mask = samples > start + 1e-10
    repeat = 1 if c.get("annulus") else c["n"]
    dp = -p[mask, 1] * 1.2
    torque = -m[mask, 3] * repeat * 1000
    axial = f[mask, 3] * repeat
    power = torque * np.pi * c["rpm"] / 30
    if (
        not np.all(np.isfinite([dp, torque, axial]))
        or min(power.mean(), dp.mean()) <= 0
    ):
        raise ValueError(f"{d}: invalid data")
    log = (d / "log").read_text()
    if not log.strip().removesuffix("Finalising parallel run").strip().endswith("End"):
        raise ValueError(f"{d}: incomplete solver log")
    courant = re.findall("Courant Number mean: [^ ]+ max: (.+)", log)
    tail = np.array(
        re.findall(r"sum local = ([^,]+), global = ([^,]+),", log)[-200:], float
    )
    last = tail[1::2] if unsteady else tail
    inlet, outlet, reverse = net_flow(d, repeat)
    if abs(inlet - c["q"]) > 1e-5 or not np.isfinite([inlet, outlet, reverse]).all():
        raise ValueError(f"{d}: invalid final flow")
    if unsteady:
        recent = samples[mask] > end - 60 / c["rpm"] + 1e-10
        delta_p = dp[recent].mean() - dp[~recent].mean()
        delta_w = power[recent].mean() - power[~recent].mean()
    vals = {
        "case": d.name,
        "model": "unsteady" if unsteady else "screen",
        "turbulence": "laminar" if c["laminar"] else "kOmegaSST",
        "geometry": "profile" if c.get("profile") else "basic",
        "zone": "local" if c.get("split") and not c.get("full_zone") else "global",
        "periodic_multiplier": repeat,
        "mount_arms": int(c.get("mount", False)),
        "cells": count,
        "rpm": c["rpm"],
        "flow_L_min": c["q"],
        "floor_mm": c["floor"],
        "vanes": c["n"],
        "lean_deg": c["lean"],
        "tip_radius_mm": c["R"],
        "root_mm": c["root"],
        "gap_mm": c["gap"],
        "roof_mm": c["roof"],
        "disc_radius_mm": c["R"] + (c.get("inset", 0.28) if c.get("profile") else 0.0),
        "blade_height_mm": c["roof"] - c["gap"],
        "shroud_radius_mm": c["shroud"],
        "band_mm": c.get("band", 0.65) if c["shroud"] > 0 else 0,
        "rim_axial_shift_mm": c.get("rise", 0.0),
        "hub_blend_height_mm": c["shoulder"][0] if c.get("shoulder") else 0,
        "stationary_cover_gap_mm": c.get("shield", 0.0),
        "boundary_radius_mm": c["outer"],
        "dt_s": c.get("dt", 0),
        "steps": c.get("unsteady", c["steps"]),
        "suction_Pa": dp.mean(),
        "sd_Pa": dp.std(),
        "torque_mNm": torque.mean(),
        "shaft_mW": power.mean(),
        "sd_mW": power.std(),
        "axial_N": axial.mean(),
        "Pa_per_shaft_W": 1000 * dp.mean() / power.mean(),
        "eta_static_pct": 100 * dp.mean() * c["q"] / 60 / power.mean(),
        "avg_samples": int(mask.sum()),
        "last_rev_change_Pa": delta_p if unsteady else "",
        "last_rev_change_mW": delta_w if unsteady else "",
        "last_net_out_L_min": outlet,
        "last_reentry_L_min": reverse,
        "last_balance_L_min": outlet - inlet,
        "max_Co": max(map(float, courant)) if courant else 0,
        "end_global_abs": abs(last[:, 1]).max(),
    }
    return {
        k: float(f"{v:.7g}") if isinstance(v, float) else v for k, v in vals.items()
    }


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("output", type=Path)
    ap.add_argument("runs", nargs="+", type=Path)
    a = ap.parse_args()
    rows = [result(d) for d in a.runs]
    with a.output.open("w", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
