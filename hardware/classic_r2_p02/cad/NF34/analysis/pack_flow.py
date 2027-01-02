"""Archive the NF34 passage inputs, samples, mesh checks and per-turn summaries."""

import argparse
import csv
import json
import re
import zipfile
from pathlib import Path

import numpy as np
import verify_series
from evaluate import result


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as fp:
        out = csv.DictWriter(fp, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def collect(root, folder, names):
    """Keep original pressure and force samples. Do not save local paths."""
    if len(names) != len(set(names)):
        raise ValueError("Repeated case names")
    folder.mkdir(parents=True, exist_ok=True)
    matrix = {}
    rows = []
    turns = []
    checks = []
    powers = []
    with zipfile.ZipFile(
        folder / "CFD-time-series.zip", "w", compression=zipfile.ZIP_DEFLATED
    ) as z:
        for name in sorted(names):
            d = root / name
            c = json.loads((d / "conditions.json").read_text())
            assert "unsteady" in c and not c.get("gas")
            c["case"] = name
            before = root / ("pre_" + name)
            spec = json.loads((before / "conditions.json").read_text())
            spec.pop("case")
            matrix[name] = spec
            assert all(c[k] == v for k, v in spec.items())
            assert c["unsteady"] == c["spr"] * c["revs"]
            assert np.isclose(c["dt"], 60 / c["rpm"] / c["spr"], atol=1e-14)
            log = (before / "meshlog").read_text()
            assert "Mesh OK" in log
            z.writestr(name + "/conditions.json", json.dumps(c, indent=2))
            row = result(d)
            rows.append(row)
            checks.append(
                {
                    "case": name,
                    "cells": row["cells"],
                    "mesh": "OK",
                    "max_nonorth_deg": float(
                        re.search(r"non-orthogonality Max: ([0-9.]+)", log)[1]
                    ),
                    "max_skew": float(re.search(r"Max skewness = ([0-9.]+)", log)[1]),
                    "Co_max": row["max_Co"],
                    "balance_L_min": row["last_balance_L_min"],
                    "last_rev_delta_p_pct": 100
                    * row["last_rev_change_Pa"]
                    / row["suction_Pa"],
                    "last_rev_delta_torque_pct": 100
                    * row["last_rev_change_mW"]
                    / row["shaft_mW"],
                }
            )
            samples = d / "postProcessing"
            files = [
                samples / "pressure/0/surfaceFieldValue.dat",
                samples / "torque/0/moment.dat",
                samples / "torque/0/force.dat",
            ]
            for path in files:
                z.write(path, name + "/" + path.name)
            p = -1.2 * np.loadtxt(files[0])[:, 1]
            m = np.loadtxt(files[1])
            mult = 1 if c.get("annulus") else c["n"]
            # All moments in a file are in Nm. Save the in-phase power in mW.
            power = m[:, [3, 6, 9]] * (-1000 * mult * 2 * np.pi * c["rpm"] / 60)
            per = c["spr"] // 5
            assert per * 5 == c["spr"] and len(p) == per * c["revs"]
            total, pressure, viscous = power[-2 * per :].mean(axis=0)
            powers.append(
                {
                    "case": name,
                    "rpm": c["rpm"],
                    "Q_Lmin": c["q"],
                    "pressure_Pa": row["suction_Pa"],
                    "total_mW": total,
                    "pressure_mW": pressure,
                    "viscous_mW": viscous,
                }
            )
            for rev in range(c["revs"]):
                sl = slice(rev * per, (rev + 1) * per)
                turns.append(
                    {
                        "case": name,
                        "rev": rev + 1,
                        "samples": per,
                        "suction_Pa": p[sl].mean(),
                        "shaft_mW": power[sl, 0].mean(),
                        "sd_Pa": p[sl].std(),
                        "sd_mW": power[sl, 0].std(),
                    }
                )
    write(folder / "transient.csv", rows)
    write(folder / "mesh_quality.csv", checks)
    write(folder / "per_revolution.csv", turns)
    write(folder / "shaft_power.csv", powers)
    verify_series.main(folder)
    return matrix


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("runs", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("names", nargs="+")
    q = ap.parse_args()
    plan = {"flow": collect(q.runs, q.out, q.names)}
    (q.out / "flow.json").write_text(json.dumps(plan, indent=2) + "\n")
