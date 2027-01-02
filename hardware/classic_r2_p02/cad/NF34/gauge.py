"""Reusable setup fork, cut from measured 0.40 or 0.45 mm shim stock. All dimensions mm."""

import argparse
from pathlib import Path

import cadquery as cq

THICKNESS = 0.40
SLOT = 2.40
PAD = 6.60  # Pocket floor datum, as in the independent mounted assembly.


def outline():
    x = SLOT / 2
    # The handle extends aft. Both tines clear the shaft throughout withdrawal.
    return (
        cq.Workplane("XY")
        .moveTo(-2.80, 3.15)
        .lineTo(-2.35, 3.60)
        .lineTo(-1.60, 3.60)
        .lineTo(-x, 3.20)
        .lineTo(-x, -2.00)
        .threePointArc((0, -2.00 - x), (x, -2.00))
        .lineTo(x, 3.20)
        .lineTo(1.60, 3.60)
        .lineTo(2.35, 3.60)
        .lineTo(2.80, 3.15)
        .lineTo(2.80, -17.00)
        .lineTo(4.50, -18.70)
        .lineTo(4.50, -35.40)
        .lineTo(3.50, -36.40)
        .lineTo(-3.50, -36.40)
        .lineTo(-4.50, -35.40)
        .lineTo(-4.50, -18.70)
        .lineTo(-2.80, -17.00)
        .close()
    )


def generate(dest, mounted, thickness=THICKNESS):
    if thickness not in (0.40, 0.45):
        raise ValueError("Use the thickness corresponding to the assembly")
    top = PAD - thickness
    dest.mkdir(parents=True)
    stem = dest / f"NF34-SetupFork-t{round(thickness * 100):03}"
    cq.exporters.exportDXF(outline(), str(stem.with_suffix(".dxf")))
    fork = outline().extrude(thickness).val().translate((0, 0, top))
    cq.exporters.export(fork, str(stem.with_suffix(".step")))
    cut = (
        cq.importers.importDXF(str(stem.with_suffix(".dxf")))
        .wires()
        .toPending()
        .extrude(thickness)
    )
    assert len(cut.solids().vals()) == 1 and cut.val().isValid()
    assert abs(cut.val().Volume() - fork.Volume()) < 1e-5
    restored = cq.importers.importStep(str(stem.with_suffix(".step"))).val()
    assert restored.isValid() and abs(restored.Volume() - fork.Volume()) < 1e-5
    box = fork.BoundingBox()
    print(
        "DXF and STEP verified. Width, length, thickness (mm)",
        box.xlen,
        box.ylen,
        box.zlen,
        flush=True,
    )
    if not mounted:
        return
    model = cq.importers.importStep(str(mounted)).solids().vals()
    from mounted import identify

    fixed, fan = identify(model, round(top - 5.90, 3))
    shaft, mount = fixed["Shaft-1x4"], fixed["Y-Mount"]
    for s in model:
        if s.BoundingBox().zmax >= top - 1e-6:
            assert fork.intersect(s).Volume() < 1e-6
    assert abs(fork.distance(shaft) - (SLOT - 1) / 2) < 1e-6
    # Contact check by a 1 micron virtual displacement towards each mating face.
    for part, sign in ((fan, -1), (mount, 1)):
        area = fork.translate((0, 0, sign * 0.001)).intersect(part).Volume() / 0.001
        assert area > 2.0
        print("Contact at", "hub" if sign < 0 else "mount", "(mm²)", area, flush=True)
    # Only the shaft projects between the height limits near the withdrawal path.
    for move in (0, 1, 2, 3, 4, 5, 10, 20):
        assert fork.translate((0, -move, 0)).distance(shaft) > 0.69999
    print("Shaft clearance through withdrawal (mm) >=", (SLOT - 1) / 2)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for fixture validation.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("out", type=Path)
    ap.add_argument(
        "--mounted",
        type=Path,
        help="Check the independent mounted STEP in the same coordinate system.",
    )
    ap.add_argument("--thickness", type=float, default=THICKNESS, choices=(0.40, 0.45))
    args = ap.parse_args()
    generate(args.out, args.mounted, args.thickness)
