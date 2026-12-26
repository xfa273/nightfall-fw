"""Offline, rotatable review of the mounted impellers. Does not modify SOLIDWORKS."""

import argparse
import base64
import csv
import json
import tempfile
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from mounted import read
from rotor import build as build_part
from rotor import dimensions


def encoded(a):
    return base64.b64encode(a.tobytes()).decode("ascii")


def object_data(solid, directory, high_detail=False):
    # The viewer is deliberately lighter than the master STEP or print mesh.
    temp = directory / "part.stl"
    assert solid.exportStl(
        str(temp),
        tolerance=0.0025 if high_detail else 0.012,
        angularTolerance=0.16 if high_detail else 0.22,
        relative=False,
    )
    m = trimesh.load_mesh(temp)
    assert m.is_volume
    cut = m.section(plane_normal=[1, 0, 0], plane_origin=[0.0005, 0, 0])
    contours = []
    if cut is not None:
        for ring in cut.discrete:
            assert np.allclose(ring[0], ring[-1])
            curves = ring[:, 1:3]
            contours.append(
                "M" + "L".join(f"{a:.4f},{b:.4f}" for a, b in curves[:-1]) + "Z"
            )
    m = trimesh.graph.smooth_shade(m, angle=np.radians(32), facet_minarea=None)
    xyz = np.round(m.vertices * 500)
    assert abs(xyz).max() < 32767
    return {
        "vertices": encoded(xyz.astype("<i2")),
        "normals": encoded(np.round(m.vertex_normals * 127).astype("i1")),
        "indices": encoded(m.faces.astype("<u4")),
        "section": "".join(contours),
    }


def fixture_parts(package, name, tmp):
    path = package / "Fixture" / f"{name}-LevelPair.step"
    halves = cq.importers.importStep(str(path)).solids().vals()
    assert len(halves) == 2
    fixture = {}
    for part in halves:
        assert part.isValid()
        side = "R" if part.Center().x > 0 else "L"
        key = f"Jig-{name}-{side}"
        assert key not in fixture
        assert abs(part.BoundingBox().zmax - 6.60) < 1e-6
        d = dimensions(name)
        assert abs(part.BoundingBox().zlen - (6.60 - d.roof - d.disc)) < 1e-6
        fixture[key] = object_data(part, tmp)
    return fixture


def meshes(package, rotors):
    parts = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in rotors:
            fixed, fan = read(package / "CAD" / f"{name}-Mounted.step")
            if not parts:
                for k, body in fixed.items():
                    parts[k] = object_data(body, Path(tmp))
            # Keep the machining-stock mesh settings at small fillets, using
            # the exact source solid to avoid lossy STEP retriangulation.
            d = dimensions(name)
            built = build_part(d, 1.03).translate((0, 0, d.gap))
            assert abs(built.Volume() / fan.Volume() - 1) < 1e-5
            parts[name] = object_data(built, Path(tmp), high_detail=True)
            assert parts[name]["section"]
            parts[name]["spec"] = {
                "n": d.n,
                "angle": d.lean,
                "vane": round(d.roof - d.gap, 2),
                "root": d.leading,
                "thickness": d.blade,
                "tip": round(d.radius - d.inset, 2),
                "jig": round(6.60 - d.roof - d.disc, 2),
                "mass": fan.Volume() * 0.00119,
                "leader": round(249 - 19 * (d.roof + d.disc / 2)),
            }
            parts.update(fixture_parts(package, name, Path(tmp)))
            print(name, fan.Volume(), flush=True)
    return parts


def performance(path, cases):
    with path.open(encoding="utf-8-sig") as f:
        rows = {r["case"]: r for r in csv.DictReader(f)}
    out = {}
    for key, names in cases.items():
        out[key] = []
        for name in names:
            row = rows[name]
            d = dimensions(key)
            mounted = name.endswith("Assembled")
            assert int(row["mount_arms"]) == int(mounted)
            assert int(row["periodic_multiplier"]) == (1 if mounted else d.n)
            if mounted:
                assert float(row["flow_L_min"]) == 2.5
            assert int(row["vanes"]) == d.n and float(row["lean_deg"]) == d.lean
            assert abs(float(row["blade_height_mm"]) - (d.roof - d.gap)) < 1e-6
            assert float(row["root_mm"]) == d.leading
            out[key].append(
                {
                    k: float(row[k])
                    for k in [
                        "suction_Pa",
                        "shaft_mW",
                        "flow_L_min",
                        "rpm",
                        "mount_arms",
                    ]
                }
            )
    return out


def build(package):
    cases = {
        "NF34U": (
            "U34Shut",
            "U34Leak",
            "U34FiveFine",
            "U34Head",
            "U34Flow",
            "U34Assembled",
        ),
        "NF34E": (
            "U34DenseWideShut",
            "U34DenseWide",
            "U34DenseWideFiveFine",
            "U34DenseWideFlow",
            "U34DenseWideHigh",
            "U34DenseWideAssembled",
        ),
        "NF34S": ("R34Shut", "R34LowFlow", "R34Head", "R34Flow", "R34Assembled"),
    }
    models = meshes(package, cases)
    data = performance(package / "Analysis" / "transient.csv", cases)
    template = Path(__file__).with_name("viewer.html").read_text()
    for token, contents in [("__CAD__", models), ("__CFD__", data)]:
        assert template.count(token) == 1
        template = template.replace(token, json.dumps(contents, separators=(",", ":")))
    (package / "NF34-Review.html").write_text(template, encoding="utf-8")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions for geometry validation.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    build(parser.parse_args().package)
