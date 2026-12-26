"""Removable pair of flat setup plates for the NF34S/R/U/E disc and Y mount, in mm."""

import argparse
import math
from pathlib import Path

import cadquery as cq

from mounted import read
from rotor import dimensions

MOUNT_Z = 6.60
INNER, OUTER, SPLIT = 8.0, 15.30, 0.45


def half(thickness):
    y = 3.0
    arm = math.sqrt(OUTER**2 - y**2)
    ri = math.sqrt(INNER**2 - SPLIT**2)
    ro = math.sqrt(OUTER**2 - SPLIT**2)
    return (
        cq.Workplane("XY")
        .moveTo(SPLIT, ri)
        .lineTo(SPLIT, ro)
        .threePointArc((OUTER * 0.6, OUTER * 0.8), (arm, y))
        .lineTo(25.0, y)
        .lineTo(25.0, -y)
        .lineTo(arm, -y)
        .threePointArc((OUTER * 0.6, -OUTER * 0.8), (SPLIT, -ro))
        .lineTo(SPLIT, -ri)
        .threePointArc((INNER, 0), (SPLIT, ri))
        .close()
        .extrude(thickness)
        .edges("|Z")
        .fillet(0.45)
    )


def generate(dest, mounted, variant):
    dest.mkdir(parents=True)
    d = dimensions(variant)
    disc_z = d.roof + d.disc
    thickness = round(MOUNT_Z - disc_z, 3)
    assert d.shoulder[-1] < INNER
    blank = half(thickness)
    assert len(blank.solids().vals()) == 1 and blank.val().isValid()
    file = dest / f"{variant}-LevelHalf-t{round(thickness * 100):03d}.dxf"
    cq.exporters.exportDXF(blank.faces("<Z").wires(), str(file))
    cut = cq.importers.importDXF(str(file)).wires().toPending().extrude(thickness)
    assert len(cut.solids().vals()) == 1 and cut.val().isValid()
    assert abs(cut.val().Volume() - blank.val().Volume()) < 1e-5
    positive = cut.val().translate((0, 0, disc_z))
    negative = positive.rotate((0, 0, 0), (0, 0, 1), 180)
    pair = cq.Assembly(name=f"{variant}-levelling-pair")
    pair.add(positive, name="Right", color=cq.Color(0.95, 0.61, 0.18))
    pair.add(negative, name="Left", color=cq.Color(0.94, 0.46, 0.12))
    step = dest / f"{variant}-LevelPair.step"
    pair.export(str(step))
    solids = cq.importers.importStep(str(step)).solids().vals()
    assert len(solids) == 2 and all(p.isValid() for p in solids)
    assert abs(solids[0].distance(solids[1]) - 2 * SPLIT) < 1e-5
    print("Identical halves, gap", 2 * SPLIT, "thickness", thickness)
    if not mounted:
        return
    fixed, fan = read(mounted)
    nominal = {"NF34S": 997.291, "NF34R": 995.401, "NF34U": 955.887, "NF34E": 939.817}
    assert abs(fan.Volume() - nominal[variant]) < 0.7, "Wrong rotor for this tool"
    for part in solids:
        bb = part.BoundingBox()
        assert max(abs(bb.ymin), abs(bb.ymax)) <= OUTER + 1e-4
        assert abs(bb.zmin - disc_z) < 1e-6 and abs(bb.zmax - MOUNT_Z) < 1e-6
        direction = 1 if part.Center().x > 0 else -1
        assert min(direction * bb.xmin, direction * bb.xmax) >= SPLIT - 1e-6
        # As each half moves outwards |x| only increases. The disc hub blend
        # ends at or before r=7.50. The spacer is ahead of the entire withdrawal path.
        axis = cq.Edge.makeLine((0, 0, 0), (0, 0, 8))
        assert part.distance(axis) >= INNER - 1e-5
        assert fixed["Front-Spacer"].BoundingBox().ymin > OUTER
        for other in [fan, *fixed.values()]:
            assert part.intersect(other).Volume() < 1e-6
        # A virtual micron of overlap measures the usable contact on both faces.
        disc = part.translate((0, 0, -0.001)).intersect(fan).Volume() * 1000
        mount = part.translate((0, 0, 0.001)).intersect(fixed["Y-Mount"])
        areas = [x.Volume() * 1000 for x in mount.Solids()]
        assert disc > 200 and len(areas) == 2 and min(areas) > 6
        print("Half", direction, "disc contact mm²", disc, "mount pads mm²", areas)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions for fixture validation.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument("--mounted", type=Path, help="Check the chosen mounted STEP")
    ap.add_argument(
        "--variant", choices=("NF34S", "NF34R", "NF34U", "NF34E"), default="NF34E"
    )
    args = ap.parse_args()
    generate(args.out, args.mounted, args.variant)
