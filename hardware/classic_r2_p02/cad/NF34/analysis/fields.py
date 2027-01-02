"""Save OpenFOAM terminal fields and inspect selected grid layers without a server.

Run with an output directory, a transient.csv file and one or more finished
case folders. The view can also be rebuilt from the compact NPZ files alone.
Only use this with passage.py meshes. All planes follow deformed mesh layers.
"""

import argparse
import base64
import csv
import json
from itertools import product
from pathlib import Path

import numpy as np
from aeroload import values


def archive(case, dest):
    config = json.loads((case / "conditions.json").read_text())
    name = case.name
    assert name.startswith(("U34", "R34")) and config["profile"] and config["split"]
    assert config["n"] in (12, 14) and config["outer"] == 23 and config["floor"] == 1.2
    assert (
        (case / "log")
        .read_text()
        .strip()
        .removesuffix("Finalising parallel run")
        .rstrip()
        .endswith("End")
    )
    config["case"] = name
    last = max((p for p in case.glob("0.*") if p.is_dir()), key=lambda p: float(p.name))
    assert np.isclose(float(last.name), config["dt"] * config["unsteady"], rtol=1e-5)
    with np.load(case / "grid.npz") as a:
        r, z, theta, ids = [a[k] for k in ("r", "z", "th", "ids")]
    mask = ids >= 0
    assert np.array_equal(ids[mask], np.arange(mask.sum()))
    active = np.zeros((len(r), theta.shape[1], len(z)), bool)
    for x, y, k in product(range(2), repeat=3):
        active[x : x + len(r) - 1, y : y + ids.shape[1], k : k + len(z) - 1] |= mask
    full = config.get("annulus", False)
    if full:
        active[:, 0] |= active[:, -1]
        active[:, -1] = False
    # Point numbering in passage.py is the C-order traversal of active points.
    points = values(case / "constant/polyMesh/points").reshape(-1, 3) * 1000
    assert active.sum() == len(points)
    theta_active = np.broadcast_to(theta[:, :, None], active.shape)[active]
    xy = points[:, 0] + 1j * points[:, 1]
    assert np.max(np.abs(np.exp(1j * theta_active) - xy / abs(xy))) < 1e-8

    def collapse(v, fallback):
        q = np.full(active.shape, np.nan)
        q[active] = v
        u = np.fmax.reduce(q, axis=1)
        assert np.nanmax(u - np.fmin.reduce(q, axis=1)) < 1e-7
        return np.where(np.isfinite(u), u, fallback)

    rad = collapse(abs(xy), r[:, None])
    height = collapse(points[:, 2], z[None, :])
    p = values(last / "p") * 1.20
    vel = values(last / "U").reshape(-1, 3)
    assert len(p) == len(vel) == mask.sum()
    assert np.all(np.isfinite(p)) and np.all(np.isfinite(vel))
    assert np.max(abs(p)) < 32000 and np.max(np.linalg.norm(vel, axis=1)) < 320
    out = dest / (name + ".npz")
    np.savez_compressed(
        out,
        conditions_json=json.dumps(config, sort_keys=True),
        time_s=float(last.name),
        radius_mm=rad,
        height_mm=height,
        nominal_z_mm=z,
        theta_rad=theta,
        cell=ids.astype(np.int32),
        pressure_Pa=p.astype(np.float32),
        velocity_m_s=vel.astype(np.float32),
    )
    with np.load(out) as check:
        assert np.max(abs(check["pressure_Pa"] - p)) < 0.001
        assert np.max(abs(check["velocity_m_s"] - vel)) < 1e-5
    return out


def packed(a):
    return base64.b64encode(a.tobytes()).decode("ascii")


def extract(path, table):
    with np.load(path) as a:
        c = json.loads(str(a["conditions_json"]))
        name = c["case"]
        row = table[name]
        assert int(row["cells"]) == len(a["pressure_Pa"])
        assert int(row["rpm"]) == c["rpm"] and float(row["flow_L_min"]) == c["q"]
        assert name == path.stem and (
            c.get("annulus", False) == (int(row["periodic_multiplier"]) == 1)
        )
        theta = a["theta_rad"]
        ids = a["cell"]
        z = a["nominal_z_mm"]
        nr, nt, _nz = ids.shape
        repeat = int(row["periodic_multiplier"])
        assert np.allclose((theta[:, -1] - theta[:, 0]) * repeat, 2 * np.pi)
        unit = np.exp(1j * theta)
        s = name.startswith("R")
        extra = name.startswith("U34DenseWide")
        if extra:
            assert c["n"] == 14 and c["lean"] == 15 and c["root"] == 4.20
        else:
            assert (
                c["n"] == 12 and c["lean"] == 25 and c["root"] == (5.60 if s else 3.05)
            )
        layers = []
        for at in (
            -1.54,
            -0.10,
            0.15,
            1.60 if s else (1.10 if extra else 1.25),
            4.60,
            7.10,
            9.4,
        ):
            k = int(np.argmin(abs(0.5 * (z[1:] + z[:-1]) - at)))
            j = ids[:, :, k]
            mask = j >= 0
            # Project each hexahedron halfway between its bottom and top.
            rr = a["radius_mm"][:, k : k + 2].mean(axis=1)
            xy = rr[:, None] * unit
            center = 0.25 * (xy[1:, 1:] + xy[1:, :-1] + xy[:-1, 1:] + xy[:-1, :-1])
            zz = a["height_mm"][:, k : k + 2].mean(axis=1)
            zc = 0.5 * (zz[1:] + zz[:-1])
            assert np.all(np.diff(rr) > 0)
            p = a["pressure_Pa"][j]
            u, v, w = a["velocity_m_s"][j].transpose(2, 0, 1)
            flat = (u + 1j * v) * np.exp(-1j * np.angle(center))
            values = np.stack([p, flat.real * 100, flat.imag * 100, w * 100], axis=-1)
            assert np.max(abs(values)) < 32767
            values[~mask] = -32768
            layers.append(
                {
                    "xyz": packed(np.stack((xy.real, xy.imag), axis=2).astype("<f4")),
                    "z": np.round(zc, 4).tolist(),
                    "grid": packed(np.rint(values).astype("<i2")),
                    "k": k,
                    "zrange": np.round(
                        [zc[mask.any(axis=1)].min(), zc[mask.any(axis=1)].max()], 3
                    ).tolist(),
                }
            )
        return {
            "name": name,
            "part": "NF34S" if s else ("NF34E" if extra else "NF34U"),
            "q": c["q"],
            "rpm": c["rpm"],
            "repeat": repeat,
            "nr": nr,
            "nt": nt,
            "cells": int(row["cells"]),
            "p": float(row["suction_Pa"]),
            "w": float(row["shaft_mW"]) / 1000,
            "seconds": float(a["time_s"]),
            "layers": layers,
        }


def main():
    if not __debug__:
        raise RuntimeError("Enable assertions to validate snapshots.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path, help="Destination of NF34-Flow.html")
    ap.add_argument("table", type=Path)
    ap.add_argument(
        "cases", type=Path, nargs="+", help="Solved cases or archived .npz files"
    )
    args = ap.parse_args()
    folder = args.output / "Analysis" / "Flow"
    folder.mkdir(parents=True, exist_ok=True)
    with args.table.open(encoding="utf-8-sig") as f:
        table = {r["case"]: r for r in csv.DictReader(f)}
    result = []
    for case in args.cases:
        path = archive(case, folder) if case.is_dir() else case
        data = extract(path, table)
        assert data["name"] not in [d["name"] for d in result]
        result.append(data)
        print(path.stem, data["cells"], data["repeat"], flush=True)
    page = Path(__file__).with_suffix(".html").read_text()
    assert page.count("__NF34_FIELDS__") == 1
    (args.output / "NF34-Flow.html").write_text(
        page.replace(
            "__NF34_FIELDS__",
            json.dumps(result, separators=(",", ":"), allow_nan=False),
        ),
        encoding="utf-8",
    )


if __name__ == "__main__":
    main()
