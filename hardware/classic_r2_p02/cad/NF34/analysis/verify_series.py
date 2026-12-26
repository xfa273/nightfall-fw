"""Recompute the pressure, torque, thrust and efficiency from exported OpenFOAM samples."""

import argparse
import csv
import io
import json
import zipfile
from pathlib import Path

import numpy as np


def read_index(path, keys):
    """Older archives may omit the two detailed tables."""
    if not path.is_file():
        return None
    with path.open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    indexed = {tuple(r[k] for k in keys): r for r in rows}
    assert len(rows) == len(indexed), f"Duplicate key in {path}"
    return indexed


def compare_rounded(row, fields):
    # Secondary tables store four decimal places, not four significant digits.
    for k, expected in fields.items():
        assert abs(float(row[k]) - expected) <= 5.01e-5, (
            row["case"],
            row.get("rev"),
            k,
            row[k],
            expected,
        )


def verify(archive, row, turns=None, breakdown=None):
    prefix = row["case"] + "/"
    c = json.loads(archive.read(prefix + "conditions.json"))

    def read(name):
        return np.loadtxt(io.BytesIO(archive.read(prefix + name)), ndmin=2)

    p = read("surfaceFieldValue.dat")
    m = read("moment.dat")
    f = read("force.dat")
    dt = c.get("dt", 1)
    steady = "unsteady" not in c
    step = 10 if steady else 5
    stop = c.get("unsteady", c["steps"])
    t = dt * np.arange(step, stop + 1, step)
    assert np.allclose(p[:, 0], t, rtol=6e-6, atol=1e-10)
    for series in (m, f):
        assert np.isfinite(series).all() and np.array_equal(series[:, 0], p[:, 0])
        assert np.allclose(
            series[:, 1:4], series[:, 4:7] + series[:, 7:10], atol=1e-10, rtol=1e-6
        )
    if steady:
        selected = t > stop - 250
    else:
        selected = (dt * stop - t) * c["rpm"] / 60 < 2 - 1e-7
    n = 1 if c.get("annulus") else c["n"]
    dp = -1.20 * p[selected, 1]
    moment = -m[selected, 3] * n * 1e3
    power = moment * (2 * np.pi * c["rpm"] / 60)
    expected = {
        "avg_samples": int(selected.sum()),
        "suction_Pa": dp.mean(),
        "sd_Pa": dp.std(),
        "torque_mNm": moment.mean(),
        "shaft_mW": power.mean(),
        "sd_mW": power.std(),
        "axial_N": f[selected, 3].mean() * n,
        "Pa_per_shaft_W": dp.mean() / (power.mean() / 1e3),
        "eta_static_pct": 100 * dp.mean() * c["q"] / (60000 * power.mean() / 1e3),
        "rpm": c["rpm"],
        "flow_L_min": c["q"],
    }
    for k, v in expected.items():
        assert np.isclose(float(row[k]), v, rtol=1e-6, atol=1e-9), (
            prefix,
            k,
            row[k],
            v,
        )
    if steady:
        return
    factor = -n * 1000 * (2 * np.pi * c["rpm"] / 60)
    if breakdown is not None:
        detail = breakdown.pop((row["case"],))
        compare_rounded(
            detail,
            {
                "total_mW": power.mean(),
                "pressure_mW": m[selected, 6].mean() * factor,
                "viscous_mW": m[selected, 9].mean() * factor,
                "rpm": c["rpm"],
                "Q_Lmin": c["q"],
            },
        )
        assert float(detail["pressure_Pa"]) == float(row["suction_Pa"])
    if turns is not None:
        # Include the endpoint of each turn. Some runs have a noninteger
        # number of samples per turn, so do not divide by equal sample counts.
        angle = t * c["rpm"] / 60
        number = np.ceil(angle - 1e-8).astype(int)
        assert abs(angle[-1] - number[-1]) < 1e-7
        for rev in range(1, number[-1] + 1):
            segment = number == rev
            suction = -1.20 * p[segment, 1]
            work_rate = m[segment, 3] * factor
            turn = turns.pop((row["case"], str(rev)))
            compare_rounded(
                turn,
                {
                    "samples": int(segment.sum()),
                    "suction_Pa": suction.mean(),
                    "shaft_mW": work_rate.mean(),
                    "sd_Pa": suction.std(),
                    "sd_mW": work_rate.std(),
                },
            )


def main(directory):
    turns = read_index(directory / "per_revolution.csv", ("case", "rev"))
    breakdown = read_index(directory / "shaft_power.csv", ("case",))
    nturns = len(turns or {})
    npowers = len(breakdown or {})
    with zipfile.ZipFile(directory / "CFD-time-series.zip") as z:
        assert z.testzip() is None
        assert len(z.namelist()) == len(set(z.namelist()))
        names = set()
        for name in ("transient.csv", "screen.csv"):
            if name == "screen.csv" and not (directory / name).exists():
                continue
            with (directory / name).open(encoding="utf-8-sig") as f:
                for row in csv.DictReader(f):
                    assert row["case"] not in names
                    names.add(row["case"])
                    verify(z, row, turns, breakdown)
        assert names == {n.split("/")[0] for n in z.namelist()}
        assert not turns and not breakdown
        print(
            f"Recomputed {len(names)} runs, {nturns} turns and {npowers} torque splits."
        )


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions to check the time series.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "analysis", type=Path, help="Folder with CSV summaries and CFD-time-series.zip"
    )
    main(ap.parse_args().analysis)
