"""Standalone solid for the Nightfall 2 suction fan. Units mm.
Coordinates in design functions are relative to the pocket floor, +Z toward motor.
Exports use an origin on the hub axis at the lowest vane face.
"""

import argparse
import math
from dataclasses import dataclass, replace
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from cadquery import Vector as V
from meshlib import mrmeshpy as mr


@dataclass(frozen=True)
class Dimensions:
    n: int = 12
    radius: float = 16.55
    leading: float = 5.60
    lean: float = 25
    gap: float = 0.30
    roof: float = 2.55
    disc: float = 0.68
    blade: float = 0.70
    hub: float = 2.10
    top: float = 6.20
    foot: float = 0.22
    inset: float = 0.28
    knee: float = 0.38
    nose: float = 0.60
    bevel: float = 0.20
    band: float = 0.0
    band_thickness: float = 0.68
    band_fillet: float = 0.18
    round_band_ends: bool = False
    rim_corner: float = 0.0
    shoulder: tuple[float, float, float, float] = (1.30, 0.58, 5.30, 7.20)


# (disk radius, start radius, disk underside, radius of partial front shroud)
VARIANTS = {
    "NF34U": (16.55, 3.05, 1.55, 0.0),
    "NF34U0": (16.55, 3.05, 1.55, 0.0),
    "NF34E": (16.55, 4.20, 1.40, 0.0),
    "NF34L": (16.55, 5.60, 1.85, 0.0),
    "NF34": (16.55, 5.60, 2.55, 0.0),
    "NF34R": (16.55, 5.60, 2.53, 10.50),
    "NF34S": (16.55, 5.60, 2.53, 10.50),
    "NF29R": (14.28, 4.20, 2.53, 10.50),
    "NF26R": (13.08, 4.20, 2.53, 10.50),
}


def dimensions(variant):
    radius, leading, roof, band = VARIANTS[variant]
    rounded = variant == "NF34S"
    return Dimensions(
        n=14 if variant == "NF34E" else 12,
        lean=15 if variant == "NF34E" else 25,
        radius=radius,
        leading=leading,
        roof=roof,
        band=band,
        foot=0.25 if variant in ("NF34U", "NF34U0", "NF34E") else 0.22,
        shoulder=(2.90, 2.50, 6.80, 7.50)
        if variant in ("NF34U", "NF34E")
        else Dimensions.shoulder,
        band_fillet=0.28 if rounded else 0.18,
        round_band_ends=rounded,
    )


def vane(d):
    """Normal offsets of a logarithmic spiral, capped by tangent semicircles."""
    w = d.blade / 2
    r0, r1 = d.leading + w, d.radius - d.inset - w
    b = math.radians(d.lean)
    r = np.linspace(r0, r1, 25)
    a = -np.tan(b) * np.log(r / r0)
    center = r * np.exp(1j * a)
    tangent = np.exp(1j * (a - b))
    l = center + 1j * w * tangent
    h = center - 1j * w * tangent

    def vec(c):
        return V(c.real, c.imag, d.gap)

    def spline(z, t):
        return cq.Edge.makeSpline(
            list(map(vec, z)), tangents=(vec(t[0]) - vec(0j), vec(t[-1]) - vec(0j))
        )

    contour = cq.Wire.assembleEdges(
        [
            spline(l, tangent),
            cq.Edge.makeThreePointArc(
                vec(l[-1]), vec(center[-1] + w * tangent[-1]), vec(h[-1])
            ),
            spline(h[::-1], -tangent[::-1]),
            cq.Edge.makeThreePointArc(
                vec(h[0]), vec(center[0] - w * tangent[0]), vec(l[0])
            ),
        ]
    )
    return cq.Solid.extrudeLinear(contour, [], (0, 0, d.roof - d.gap + 0.06))


def add_band_sector(d, blade):
    """Integrate one sector of the reinforcing ring before the circular pattern."""
    origin = V(0, 0, d.gap)
    inner = 7.0
    pitch = 360 / d.n
    # Locate both seams halfway between neighbouring logarithmic spirals.
    mid_radius = math.sqrt(inner * d.band)
    angle = -math.degrees(
        math.tan(math.radians(d.lean))
        * math.log(mid_radius / (d.leading + d.blade / 2))
    )
    sector = cq.Solid.makeCylinder(d.band, d.band_thickness, origin, V(0, 0, 1), pitch)
    sector = sector.cut(cq.Solid.makeCylinder(inner, d.band_thickness, origin))
    sector = sector.rotate((0, 0, 0), (0, 0, 1), angle - pitch / 2)
    joined = blade.fuse(sector).clean()
    assert len(joined.Solids()) == 1
    part = joined.Solids()[0]
    roots = []
    height = d.gap + d.band_thickness
    for edge in part.Edges():
        bb = edge.BoundingBox()
        if (
            max(abs(bb.zmin - height), abs(bb.zmax - height)) < 1e-6
            and edge.geomType() == "BSPLINE"
        ):
            roots.append(edge)
    assert len(roots) == 2
    if d.round_band_ends:
        # Round the four vertical inside corners in plan at the same time as
        # the upper junction. Exclude the two temporary radial sector seams.
        ends = []
        for edge in part.Edges():
            bb = edge.BoundingBox()
            if (
                max(bb.xlen, bb.ylen) > 1e-5
                or abs(bb.zmin - d.gap) > 1e-5
                or abs(bb.zmax - height) > 1e-5
            ):
                continue
            if any(
                f.geomType() in ("EXTRUSION", "BSPLINE")
                for f in edge.ancestors(part, "Face").Faces()
            ):
                ends.append(edge)
        assert len(ends) == 4
        roots = ends + roots
    return part.fillet(d.band_fillet, roots)


def enclosed_periphery(d, blank):
    """One-piece outer dam, flush with all vane tips. Inlet face stays open.

    Machine the concave junctions between upright walls first, followed
    by the rolling blend to the disc. Vane ends overlap the ring so that
    the contact has full thickness. The outlet is below the moving rim.
    """
    z, R = d.roof, d.radius
    inner = R - d.inset
    assert not d.band and d.inset >= 0.60 and d.inset > d.foot
    assert d.rim_corner > d.foot and d.foot < z - d.gap
    blade = vane(replace(d, inset=0.13))
    base, thickness = V(0, 0, d.gap), z - d.gap + 0.028
    ring = cq.Solid.makeCylinder(R, thickness, base).cut(
        cq.Solid.makeCylinder(inner, thickness, base)
    )
    joined = blank.fuse(
        ring, *(blade.rotate((0, 0, 0), (0, 0, 1), i * 360 / d.n) for i in range(d.n))
    ).clean()
    assert len(joined.Solids()) == 1 and joined.isValid()
    upright = []
    for e in joined.Edges():
        center, box = e.Center(), e.BoundingBox()
        if (
            abs(math.hypot(center.x, center.y) - inner) < 1e-5
            and box.zlen > z - d.gap - 1e-5
            and box.xlen < 1e-4
        ):
            upright.append(e)
    assert len(upright) == 2 * d.n
    part = joined.Solids()[0].fillet(d.rim_corner, upright)
    assert part.isValid()
    junction = [
        e
        for e in part.Edges()
        if max(abs(e.BoundingBox().zmin - z), abs(e.BoundingBox().zmax - z)) < 1e-5
    ]
    assert len(junction) >= 6 * d.n
    part = part.Solids()[0].fillet(d.foot, junction)
    assert part.isValid() and len(part.Solids()) == 1
    return part.translate((0, 0, -d.gap))


def build(d, bore):
    """Turned top profile with two hub blends, then round all blade junctions."""
    H, R, b, T = d.hub, d.radius, bore / 2, d.top
    z, t = d.roof, d.roof + d.disc
    # Form the large root blend on a turned blank before cutting it back to
    # the final outside diameter. This keeps the vane near the rim without
    # requiring a sharp fillet at its inner, most heavily loaded end.
    turn = d.inset <= d.foot
    blank = R + d.foot + 0.10 if turn else R
    # Nose and lead-ins are outside the straight length quoted for the bore.
    nose = z - d.nose
    assert d.nose < d.roof - d.gap and d.knee + d.bevel < d.nose
    height, control, radius, end = d.shoulder
    p = (
        cq.Workplane("XZ")
        .moveTo(b + 0.18, T)
        .lineTo(H - 0.18, T)
        .lineTo(H, T - 0.18)
        .lineTo(H, t + height)
        .bezier([(H, t + control), (radius, t), (end, t)], includeCurrent=True)
        .lineTo(blank, t)
        .lineTo(blank, z)
        .lineTo(H + d.knee, z)
        .radiusArc((H, z - d.knee), -d.knee)
        .lineTo(H, nose + d.bevel)
        .lineTo(H - d.bevel, nose)
        .lineTo(b + 0.16, nose)
        .lineTo(b, nose + 0.16)
        .lineTo(b, T - 0.18)
        .close()
        .revolve(360)
        .val()
    )
    if d.rim_corner:
        return enclosed_periphery(d, p)
    blade = vane(d)
    if d.band:
        blade = add_band_sector(d, blade)
    assert p.isValid() and blade.isValid()
    joined = p.fuse(
        *(blade.rotate((0, 0, 0), (0, 0, 1), i * 360 / d.n) for i in range(d.n))
    )
    if d.band:
        joined = joined.clean()
    assert len(joined.Solids()) == 1 and joined.isValid()
    edges = []
    for e in joined.Edges():
        box = e.BoundingBox()
        if (
            max(abs(box.zmin - z), abs(box.zmax - z)) < 1e-5
            and e.Length() < R * 1.7
            and (e.geomType() != "CIRCLE" or e.radius() < d.blade)
        ):
            edges.append(e)
    assert len(edges) == d.n * 4, (len(edges), d.n)
    solid = joined.Solids()[0].fillet(d.foot, edges)
    if turn:
        assert 0 < d.inset < d.foot and not d.band
        solid = solid.intersect(cq.Solid.makeCylinder(R, T + 1.0)).clean()
    assert len(solid.Solids()) == 1 and solid.isValid()
    return solid.translate((0, 0, -d.gap))


def refine_bore(mesh, diameter, subdivisions=3):
    """Reduce chord error only on the cylindrical fit, including both lead-ins.

    Split every angular cylinder edge in both incident triangles. Conical
    neighbours share the same inserted rim points as the bore. The nominal
    vertex radius and all axial positions on the two rims remain unchanged.
    """
    v, f = mesh.vertices.copy(), mesh.faces.copy()
    radius = diameter / 2
    for _ in range(subdivisions):
        at_bore = np.abs(np.linalg.norm(v[:, :2], axis=1) - radius) < 1e-6
        touched = at_bore[f].sum(axis=1) >= 2
        untouched = f[~touched]
        verts = []
        faces = []
        index = {}
        for tri in f[touched].tolist():
            # mid[j] lies on edge j -> j+1, or is None for edges left whole.
            mid = [None] * 3
            for j, a in enumerate(tri):
                b = tri[(j + 1) % 3]
                if not (at_bore[a] and at_bore[b]):
                    continue
                if np.linalg.norm(v[a, :2] - v[b, :2]) < 1e-6:
                    continue
                k = (min(a, b), max(a, b))
                if k not in index:
                    x = (v[a] + v[b]) / 2
                    x[:2] *= radius / np.linalg.norm(x[:2])
                    index[k] = len(v) + len(verts)
                    verts.append(x)
                mid[j] = index[k]
            count = sum(x is not None for x in mid)
            if not count:
                faces.append(tri)
            elif count == 3:
                for i in range(3):
                    faces.append([tri[i], mid[i], mid[i - 1]])
                faces.append(mid)
            else:
                i = (
                    mid.index(None)
                    if count == 2
                    else next(j for j, x in enumerate(mid) if x is not None)
                )
                a, b, c = tri[i:] + tri[:i]
                u, w, t = mid[i:] + mid[:i]
                if count == 1:
                    faces.extend([[a, u, c], [u, b, c]])
                else:
                    faces.extend([[a, b, w], [a, w, t], [t, w, c]])
        assert verts
        f = np.vstack((untouched, faces))
        v = np.vstack((v, verts))
    return trimesh.Trimesh(vertices=v, faces=f, process=False)


def export(solid, path, d, bore=None):
    cq.exporters.export(solid, str(path.with_suffix(".step")))
    written = solid.exportStl(
        str(path.with_suffix(".stl")),
        tolerance=0.0025,
        angularTolerance=0.16,
        relative=False,
    )
    if not written:
        raise OSError(f"STL write failed for {path}")
    # Recompute normals from stored float32 vertices, avoiding OCCT roundoff differences.
    stl = path.with_suffix(".stl")
    raw = trimesh.load_mesh(stl, process=False)
    if bore is not None:
        raw.merge_vertices()
        raw = refine_bore(raw, bore)
    trimesh.Trimesh(vertices=raw.vertices, faces=raw.faces, process=False).export(stl)
    m = trimesh.load_mesh(stl)
    print(
        path,
        solid.Volume(),
        m.is_volume,
        m.euler_number,
        len(m.faces),
        m.volume,
        m.bounds,
        m.center_mass,
        m.moment_inertia[2, 2] * 1.19e-12,
    )
    topo = mr.loadMesh(str(path.with_suffix(".stl")))
    assert topo.topology.findNumHoles() == 0 and not len(
        mr.findSelfCollidingTriangles(topo)
    )
    # One shaft bore, plus one additional passage for each pair of bridged blades.
    expected_euler = -2 * d.n if d.band else 0
    assert (
        m.is_volume
        and len(m.split(only_watertight=False)) == 1
        and m.euler_number == expected_euler
    )
    assert abs(m.volume / solid.Volume() - 1) < 0.0008
    assert np.linalg.norm(m.center_mass[:2]) < 0.0005
    assert abs(np.hypot(*m.vertices[:, :2].T).max() - d.radius) < 1e-5
    assert abs(m.bounds[0, 2]) < 1e-6 and abs(m.bounds[1, 2] - (d.top - d.gap)) < 1e-6
    restored = cq.importers.importStep(str(path.with_suffix(".step"))).val()
    assert restored.isValid() and len(restored.Solids()) == 1
    assert abs(restored.Volume() / solid.Volume() - 1) < 1e-5


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for geometry validation.")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "out", type=Path, help="New directory for generated STEP and STL files"
    )
    parser.add_argument(
        "--variant",
        choices=sorted(VARIANTS),
        default="NF34E",
        help="S and R models have an integral partial front shroud",
    )
    args = parser.parse_args()
    directory = args.out
    directory.mkdir(parents=True)
    d = dimensions(args.variant)
    for label, diameter in [("Stock", 0.90), ("Fit", 1.03)]:
        path = directory / (args.variant + "-" + label)
        export(build(d, diameter), path, d)
        # Only the machining stock goes to the printer.
        if label == "Fit":
            path.with_suffix(".stl").unlink()
