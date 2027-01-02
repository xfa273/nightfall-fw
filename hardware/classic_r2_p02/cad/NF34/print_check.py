"""Audit a final STL independently of the STEP import, using physical sections in mm."""

import argparse
import csv
from hashlib import sha256
from itertools import combinations
from pathlib import Path

import numpy as np
import trimesh
from meshlib import mrmeshpy as mr
from shapely.geometry import Point, Polygon

from rotor import dimensions


def sections(mesh, height):
    path = mesh.section(plane_normal=(0, 0, 1), plane_origin=(0, 0, height))
    shapes = []
    for points in path.discrete:
        assert np.allclose(points[0], points[-1])
        shape = Polygon(points[:, :2])
        assert shape.is_valid
        shapes.append(shape)
    return shapes


def sweep(loops, radius):
    ring = Point(0, 0).buffer(radius, quad_segs=1024).boundary
    # n-fold phase of all pairs of intersection points on a sampling circle.
    angles = []
    lengths = []
    for p in loops:
        points = p.boundary.intersection(ring)
        assert len(points.geoms) == 2
        first, last = points.geoms
        lengths.append(first.distance(last))
        for q in points.geoms:
            angles.append(np.arctan2(q.y, q.x))
    return np.mean(np.exp(1j * len(loops) * np.array(angles))), np.array(lengths)


def verify(path, design=None, diameter_bore=0.90):
    name = path.stem.removesuffix("-Stock")
    d = design if design is not None else dimensions(name)
    m = trimesh.load_mesh(path)
    assert m.is_volume and len(m.split(only_watertight=False)) == 1
    assert m.euler_number == (-2 * d.n if d.band else 0)
    raw = mr.loadMesh(str(path))
    holes = raw.topology.findNumHoles()
    collisions = len(mr.findSelfCollidingTriangles(raw))
    assert not (holes or collisions)
    diameter = 2 * np.max(np.linalg.norm(m.vertices[:, :2], axis=1))
    assert abs(diameter - 2 * d.radius) < 1e-4
    assert abs(m.bounds[0, 2]) < 1e-5 and abs(m.bounds[1, 2] - (d.top - d.gap)) < 1e-5
    # Straight bore, above the shoulder. The polygon inradius includes faceting.
    boss_z = max(5.13, d.roof - d.gap + d.disc + d.shoulder[0] + 0.04)
    assert boss_z < d.top - d.gap - 0.18
    hub = sections(m, boss_z)
    assert len(hub) == 2
    origin = Point(0, 0)
    bore, outer = sorted(2 * origin.distance(x.boundary) for x in hub)
    assert abs(bore - diameter_bore) < 0.005 and abs(outer - 2 * d.hub) < 0.005
    z = (
        1.13
        if d.band
        else round(
            min(
                0.26, 0.50 * (d.roof - d.gap - d.foot), 0.50 * (d.roof - d.gap - d.nose)
            ),
            5,
        )
    )
    assert z > 0
    vanes = sections(m, z)
    extra = {}
    if d.rim_corner:
        # Below the hub the connected transverse section has an outer
        # circle and a single inner contour running around every vane.
        inside, outside = sorted(vanes, key=lambda p: p.area)
        assert outside.contains(inside) and inside.contains(origin)
        wall = outside.boundary.distance(inside.boundary)
        assert abs(wall - d.inset) < 0.006
        stop = d.radius - d.inset - 2 * d.rim_corner
        assert stop > 11.2
        clip = origin.buffer(stop, quad_segs=1024)
        vanes = list(clip.difference(inside).geoms)
        extra = {"rim_min_mm": round(wall, 5), "isolation_radius_mm": stop}
    else:
        stop = d.radius - d.inset
    assert len(vanes) == d.n
    assert all(not p.contains(origin) for p in vanes)
    start = np.array([p.distance(origin) for p in vanes])
    end = np.array([np.max(np.linalg.norm(p.exterior.coords, axis=1)) for p in vanes])
    assert max(abs(start - d.leading)) < 0.005
    assert max(abs(end - stop)) < 0.005
    gap = min(p.distance(q) for p, q in combinations(vanes, 2))
    lo, w0 = sweep(vanes, 8.0)
    hi, w1 = sweep(vanes, 11.0)
    beta = np.degrees(np.arctan(-np.angle(hi / lo) / d.n / np.log(11 / 8)))
    t = np.r_[w0, w1] * np.cos(np.deg2rad(beta))
    assert abs(beta - d.lean) < 0.3 and max(abs(t - d.blade)) < 0.01
    return {
        "part": name,
        "triangles": len(m.faces),
        "connected_volumes": 1,
        "boundary_loops": holes,
        "self_intersection_faces": collisions,
        "euler": m.euler_number,
        "diameter_mm": round(diameter, 5),
        "height_mm": round(m.extents[2], 5),
        (
            "pilot_inscribed_diameter_mm"
            if design is None
            else "bore_inscribed_diameter_mm"
        ): round(bore, 5),
        "hub_inscribed_diameter_mm": round(outer, 5),
        "section_z_from_vane_bottom_mm": z,
        "vane_count": len(vanes),
        "minimum_radius_mm": round(start.min(), 5),
        "maximum_radius_mm": round(
            d.radius - d.inset if d.rim_corner else end.max(), 5
        ),
        **extra,
        "minimum_gap_at_section_mm": round(gap, 5),
        "estimated_backward_angle_deg": round(beta, 3),
        "estimated_normal_width_min_mm": round(t.min(), 5),
        "estimated_normal_width_max_mm": round(t.max(), 5),
        "volume_mm3": round(m.volume, 5),
        "STL_sha256": sha256(path.read_bytes()).hexdigest(),
    }


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions to validate the print meshes.")
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("stl", nargs="+", type=Path)
    args = p.parse_args()
    rows = [verify(f) for f in args.stl]
    with args.output.open("w", encoding="utf-8", newline="") as f:
        out = csv.DictWriter(f, fieldnames=rows[0])
        out.writeheader()
        out.writerows(rows)
