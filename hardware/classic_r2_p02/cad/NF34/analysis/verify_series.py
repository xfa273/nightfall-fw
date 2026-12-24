"""Recompute the pressure, torque, thrust and efficiency from exported OpenFOAM samples."""

import argparse
import csv
import io
import json
import zipfile
from pathlib import Path

import numpy as np


def verify(archive, row):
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


def main(directory):
    with zipfile.ZipFile(directory / "CFD-time-series.zip") as z:
        assert z.testzip() is None
        names = set()
        for name in ("transient.csv", "screen.csv"):
            with (directory / name).open(encoding="utf-8-sig") as f:
                for row in csv.DictReader(f):
                    assert row["case"] not in names
                    names.add(row["case"])
                    verify(z, row)
        assert names == {n.split("/")[0] for n in z.namelist()}
        print("Passed", len(names), "independent checks against complete time series.")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions to check the time series.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "analysis", type=Path, help="Folder with CSV summaries and CFD-time-series.zip"
    )
    main(ap.parse_args().analysis)
