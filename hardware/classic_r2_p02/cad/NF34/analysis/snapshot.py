"""Terminal volume fields for NF34P, NF34C and W011 including fillets and deformed vertices.

Every rendered cell is mapped to a solver cell. The archived vertex array
contains NaNs outside the fluid mesh. Only the view quantizes p and velocity.
"""

import argparse
import csv
import json
import re
from itertools import product
from pathlib import Path

import numpy as np
from aeroload import values
from fields import packed

PLANES = (-1.54, -0.1, 0.11, 0.65, 2.60, 7.10, 9.4)


def snapshot(case, dest, primary="M150"):
    cfg = json.loads((case / "conditions.json").read_text())
    name = case.name
    assert re.fullmatch(r"[a-zA-Z0-9_-]+", name)
    assert (
        cfg["nominal_key"] == primary
        and cfg["board_hole"]
        and cfg["outer"] == 23
        and cfg["floor"] == 1.2
    )
    assert cfg["vane_fillet"] > 0 and not cfg.get("gas") and not cfg.get("tet_mm")
    assert (
        (case / "log")
        .read_text()
        .strip()
        .removesuffix("Finalising parallel run")
        .strip()
        .endswith("End")
    )
    cfg["case"] = name
    last = max((p for p in case.glob("0.*") if p.is_dir()), key=lambda p: float(p.name))
    assert np.isclose(float(last.name), cfg["dt"] * cfg["unsteady"], rtol=1e-5)
    with np.load(case / "grid.npz") as a:
        r, z, ids = a["r"], a["z"], a["ids"]
    nr, nt, nz = ids.shape
    mask = ids >= 0
    assert np.array_equal(ids[mask], np.arange(mask.sum()))
    live = np.zeros((nr + 1, nt + 1, nz + 1), bool)
    for i, j, k in product(range(2), repeat=3):
        live[i : i + nr, j : j + nt, k : k + nz] |= mask
    full = cfg.get("annulus", False)
    if full:
        live[:, 0] |= live[:, -1]
        live[:, -1] = False
    vertices = values(case / "constant/polyMesh/points").reshape(-1, 3) * 1000
    if cfg.get("sliding"):
        # Project an integer-turn field. AMI zones have extra copies of
        # the interface points, appended after the original point list.
        assert np.isclose(cfg["periods"], round(cfg["periods"]))
        moved = values(last / "polyMesh/points").reshape(-1, 3) * 1000
        assert np.allclose(moved, vertices, rtol=0, atol=5e-5)
        # Early full-annulus calculations predate the explicit AMI flag.
        # Confirm against the actual boundary type before joining duplicates.
        ami = "cyclicAMI" in (case / "constant/polyMesh/boundary").read_text()
        assert ami == cfg.get("use_ami", full) == full
        if ami:
            from scipy.spatial import cKDTree

            count = int(live.sum())
            assert full and len(vertices) > count
            err = cKDTree(vertices[:count]).query(vertices[count:])[0]
            assert err.max() < 1.0e-6
            vertices = vertices[:count]
    assert live.sum() == len(vertices)
    xyz = np.full((*live.shape, 3), np.nan)
    xyz[live] = vertices
    if full:
        xyz[:, -1] = xyz[:, 0]
    # Verify shared seam geometry or rotational pair in the periodic model.
    seam = xyz[:, 0]
    rot = np.exp(2j * np.pi / (1 if full else cfg["n"]))
    assert np.allclose(
        (seam[..., 0] + 1j * seam[..., 1]) * rot,
        xyz[:, -1, :, 0] + 1j * xyz[:, -1, :, 1],
        equal_nan=True,
        atol=1e-7,
    )
    assert np.allclose(seam[..., 2], xyz[:, -1, :, 2], equal_nan=True, atol=1e-7)
    for i, j, k in product(range(2), repeat=3):
        assert np.isfinite(xyz[i : i + nr, j : j + nt, k : k + nz, 0][mask]).all()
    p = 1.2 * values(last / "p")
    v = values(last / "U").reshape(-1, 3)
    assert len(p) == len(v) == mask.sum()
    assert np.max(abs(p)) < 32000 and np.max(np.linalg.norm(v, axis=1)) < 320
    out = dest / (name + ".npz")
    np.savez_compressed(
        out,
        conditions_json=json.dumps(cfg, sort_keys=True),
        time_s=float(last.name),
        nominal_r_mm=r,
        nominal_z_mm=z,
        vertices_mm=xyz.astype(np.float32),
        cell=ids.astype(np.int32),
        pressure_Pa=p.astype(np.float32),
        velocity_m_s=v.astype(np.float32),
    )
    with np.load(out) as a:
        assert np.max(abs(a["pressure_Pa"] - p)) < 0.001
        assert np.max(abs(a["velocity_m_s"] - v)) < 1e-5
        assert np.nanmax(abs(a["vertices_mm"] - xyz)) < 1.1e-6
    return out


def slice_field(data, h):
    z = data["nominal_z_mm"]
    k = int(np.argmin(abs((z[1:] + z[:-1]) / 2 - h)))
    j = data["cell"][:, :, k]
    mask = j >= 0
    nodes = data["vertices_mm"][:, :, k : k + 2, :].mean(axis=2)
    middle = (nodes[:-1, :-1] + nodes[1:, :-1] + nodes[1:, 1:] + nodes[:-1, 1:]) * 0.25
    rho = np.hypot(*middle[..., :2].transpose(2, 0, 1))
    x = middle[..., 0] / rho
    y = middle[..., 1] / rho
    u, v, w = data["velocity_m_s"][j].transpose(2, 0, 1)
    p = data["pressure_Pa"][j]
    vals = np.stack([p, x * u + y * v, x * v - y * u, w], axis=2)
    assert np.isfinite(vals[mask]).all()
    vals[~mask] = np.nan
    return k, nodes, middle, mask, vals


def extract(path, row, part="NF34P", primary="M150"):
    with np.load(path) as a:
        data = dict(a)
    cfg = json.loads(str(data["conditions_json"]))
    assert cfg["nominal_key"] == primary
    assert cfg["case"] == row["case"] == path.stem and re.fullmatch(
        r"[a-zA-Z0-9_-]+", path.stem
    )
    assert (
        int(row["cells"]) == len(data["pressure_Pa"])
        and int(row["rpm"]) == cfg["rpm"]
        and float(row["flow_L_min"]) == cfg["q"]
    )
    repeat = int(row["periodic_multiplier"])
    assert (repeat == 1) == cfg.get("annulus", False)
    nr, nt, _ = data["cell"].shape
    layers = []
    for h in PLANES:
        k, nodes, mid, mask, vals = slice_field(data, h)
        vals *= np.array([1, 100, 100, 100])
        assert np.nanmax(abs(vals)) < 32767
        vals[~mask] = -32768
        height = mid[..., 2][mask]
        layers.append(
            {
                "xyz": packed(np.nan_to_num(nodes[..., :2]).astype("<f4")),
                "z": packed(np.nan_to_num(mid[..., 2]).astype("<f4")),
                "grid": packed(np.rint(vals).astype("<i2")),
                "k": k,
                "zrange": [round(float(f(height)), 3) for f in [np.min, np.max]],
            }
        )
    return {
        "name": path.stem,
        "part": part,
        "method": "移動" if cfg.get("sliding") else "MRF",
        "q": cfg["q"],
        "rpm": cfg["rpm"],
        "repeat": repeat,
        "nr": nr,
        "nt": nt,
        "cells": int(row["cells"]),
        "p": float(row["suction_Pa"]),
        "w": float(row["shaft_mW"]) / 1000,
        "seconds": float(data["time_s"]),
        "layers": layers,
    }


def offline(output, table, cases, moving=None, results=None):
    meta = json.loads((output / "Checks/print.json").read_text())
    part = meta["part"].removesuffix("-097")
    code = meta["design"]
    assert {"NF34P": "M150", "NF34C": "C140", "NF34W011": "W011"}[part] == code
    results = results or output
    if code == "W011":
        assert output.resolve() == (results / "Alternatives" / code).resolve()
    else:
        assert results == output
    dest = results / "Analysis/Flow"
    dest.mkdir(parents=True, exist_ok=True)
    rows = {r["case"]: r for r in csv.DictReader(table.open(encoding="utf-8-sig"))}
    if moving:
        extra = {
            r["case"]: r for r in csv.DictReader(moving.open(encoding="utf-8-sig"))
        }
        assert not rows.keys() & extra.keys()
        rows.update(extra)
    views = []
    for case in cases:
        path = snapshot(case, dest, code) if case.is_dir() else case
        row = rows[path.stem]
        geom = meta["dimensions_mm"]
        assert int(row["vanes"]) == geom["n"] and np.isclose(
            float(row["lean_deg"]), geom["lean"]
        )
        assert (
            abs(float(row["blade_height_mm"]) - (geom["roof"] - geom["gap"])) < 1.0e-5
        )
        views.append(extract(path, row, part, code))
    page = Path(__file__).with_name("fields.html").read_text()
    for old, new in [
        ("NF34-Review.html", "NF34P-Review.html"),
        ("NF34-Design.pdf", "NF34P-Design.pdf"),
        ("羽根車のまわりの圧力と流速", "NF34P　圧力と流速"),
        ("[-1600, -1200, -800, -400, 0, 400]", "[-6000, -4500, -3000, -1500, 0, 1500]"),
        ("[-8, -4, 0, 4, 8]", "[-16, -8, 0, 8, 16]"),
        ("[-10, 0, 15, 30, 45, 60]", "[-20, 0, 30, 60, 90, 120]"),
        (
            "const xy = code(layer.xyz, Float32Array),",
            "const xy = code(layer.xyz, Float32Array), heights=code(layer.z,Float32Array),",
        ),
        ("z: layer.z[i]", "z: heights[i*data.nt+j]"),
        (
            'd.part + "　" + (d.repeat',
            'd.method + " " + one(d.rpm/1000) + "k　" + (d.repeat',
        ),
        ("局所 MRF", "移動格子（移動）または回転座標系（MRF）"),
        ("+ d.name;", '+ d.method + "　" + d.name;'),
        (
            "羽根車の外周の反りは直線で近似しました。",
            "羽根車のたわみと取付部の沈み込みを考慮しています。",
        ),
        ("__NF34_FIELDS__", json.dumps(views, allow_nan=False, separators=(",", ":"))),
    ]:
        assert old in page, old
        page = page.replace(
            old, new if old == "__NF34_FIELDS__" else new.replace("NF34P", part)
        )
    if code == "W011":
        page = page.replace("NF34W011-Design.pdf", "NF34-Selection.pdf").replace(
            "設計・組付図と解析条件を確認する", "形状の比較と解析条件を確認する"
        )
    elif code == "M150":
        page = page.replace("NF34P-Design.pdf", "NF34P-Drawing.pdf").replace(
            "設計・組付図と解析条件を確認する", "製作・組付図を確認する"
        )
    (results / (part + "-Flow.html")).write_text(page)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output", type=Path)
    ap.add_argument("table", type=Path)
    ap.add_argument("cases", type=Path, nargs="+")
    ap.add_argument("--moving", type=Path)
    ap.add_argument(
        "--results", type=Path, help="Shared results directory for Alternatives/W011"
    )
    q = ap.parse_args()
    offline(q.output, q.table, q.cases, q.moving, q.results)
