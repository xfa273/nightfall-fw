"""Re-use the five fixed reference bodies from a Nightfall 2 mounted STEP.

Coordinates in mm. Report a nominal press-fit separately from running clearances.
The study is independent of the source SOLIDWORKS assembly.
"""

import argparse
import json
from math import pi
from pathlib import Path

import cadquery as cq

# The bounding boxes identify this particular set of reference components.
# Different motor lengths or a revised mount must be checked independently.
REFERENCE = {
    "Main-Plate": ((52, 88.5, -0.4, 0.6), (0.21, 0.28, 0.35)),
    "Y-Mount": ((37, 41.5, 6.6, 7.6), (0.15, 0.45, 0.39)),
    "Front-Spacer": ((3.5, 3, -0.2, 7.6), (0.36, 0.40, 0.45)),
    "MK07-body": ((7, 7, 7.6, 24.6), (0.52, 0.59, 0.64)),
    "Shaft-1x4": ((1, 1, 3.6, 7.6), (0.95, 0.65, 0.2)),
}
GAPS = (0.30, 0.25)


def matches(s, target):
    b = s.BoundingBox()
    actual = (b.xlen, b.ylen, b.zmin, b.zmax)
    return all(abs(x - y) < 0.0001 for x, y in zip(actual, target, strict=True))


def identify(solids, gap=0.30):
    if gap not in GAPS:
        raise ValueError("Unsupported pocket floor clearance")
    assert len(solids) == 6 and all(s.isValid() for s in solids)
    unused = list(solids)
    fixed = {}
    for key, (box, _) in REFERENCE.items():
        (s,) = [s for s in unused if matches(s, box)]
        fixed[key] = s
        unused.remove(s)
    (fan,) = unused
    b = fan.BoundingBox()
    assert matches(fan, (b.xlen, b.xlen, gap, gap + 5.90))
    assert b.xlen <= 33.1001 and abs(b.xmin + b.xmax) < 0.0001
    assert abs(b.ymin + b.ymax) < 0.0001
    return fixed, fan


def read(path, gap=0.30):
    return identify(cq.importers.importStep(str(path)).solids().vals(), gap)


def verify(path, bore=1.03, gap=0.30):
    assert bore in (0.97, 1.03)
    fixed, fan = read(path, gap)
    expected = {
        "Main-Plate": gap,
        "Y-Mount": 0.70 - gap,
        "Shaft-1x4": 0.015,
        "MK07-body": 1.70 - gap,
    }
    # A cylinder with the finish bore conservatively covers all blade angles.
    radius = fan.BoundingBox().xlen / 2
    sweep = (
        cq.Workplane("XY", origin=(0, 0, gap))
        .circle(radius)
        .circle(bore / 2)
        .extrude(5.90)
        .val()
    )
    fixed_info = {}
    for name, solid in fixed.items():
        clearance = fan.distance(solid)
        swept = sweep.distance(solid)
        # In the 0.97 mm drawing, the 1 mm shaft intentionally occupies
        # 15 microns radially. Only this prescribed overlap may be present.
        joint = name == "Shaft-1x4" and bore == 0.97
        if joint:
            extra = shaft_overlap(bore, gap)
            overlap = fan.intersect(solid).Volume()
            assert abs(overlap - extra) < 1e-5
            assert max(clearance, swept) < 1e-6
        else:
            assert swept > 0 and clearance > 0 and swept < clearance + 0.0001
        if name in expected and not joint:
            assert abs(clearance - expected[name]) < 0.0001
        fixed_info[name] = {
            "volume_mm3": solid.Volume(),
            "minimum_distance_mm": clearance,
            "swept_clearance_mm": swept,
            "center_mm": solid.Center().toTuple(),
        }
        if joint:
            fixed_info[name].update(
                drawing_bore_mm=bore,
                nominal_shaft_mm=1.0,
                intentional_diametric_overlap_mm=round(1.0 - bore, 4),
                nominal_intersection_mm3=overlap,
                analytical_intersection_mm3=extra,
                axial_engagement_mm=round(2.30 + gap, 3),
                straight_engagement_mm=round(2.12 + gap, 3),
            )
    return {
        "rotor_mm3": fan.Volume(),
        "rotor_center_mm": fan.Center().toTuple(),
        "rotor_diameter_mm": 2 * radius,
        "pocket_radial_clearance_mm": 17 - radius,
        "mounted_step_all_valid": True,
        "other_solids": fixed_info,
    }


def shaft_overlap(bore, gap=0.30):
    # Straight seat from Z3.60 to Z(5.72 + gap), then 0.18 mm of 45-degree entry.
    r, s = bore / 2, 0.50
    return pi * ((s * s - r * r) * (2.12 + gap) + s * s * (s - r) - (s**3 - r**3) / 3)


def assemble(reference, part, path, bore=1.03, gap=0.30):
    if gap not in GAPS:
        raise ValueError("Unsupported pocket floor clearance")
    assert not path.exists() and part.name.endswith(
        "-Fit.step" if bore == 1.03 else "-097.step"
    )
    fixed, _ = read(reference)
    fan = cq.importers.importStep(str(part)).solids().vals()
    assert len(fan) == 1 and fan[0].isValid()
    study = cq.Assembly(name=path.stem)
    for name, solid in fixed.items():
        study.add(solid, name=name, color=cq.Color(*REFERENCE[name][1]))
    study.add(
        fan[0].translate((0, 0, gap)),
        name=part.stem,
        color=cq.Color(0.04, 0.63, 0.69),
    )
    study.export(str(path))
    result = verify(path, bore, gap)
    assert abs(result["rotor_mm3"] / fan[0].Volume() - 1) < 1e-5
    return result


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for assembly checks.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mounted", type=Path, help="Mounted STEP to verify")
    ap.add_argument("--replace", type=Path, help="Reassemble a copy with a rotor STEP")
    ap.add_argument("--output", type=Path, help="New STEP path for --replace")
    ap.add_argument(
        "--bore",
        type=float,
        choices=(0.97, 1.03),
        default=1.03,
        help="Drawing bore. Select .97 to audit the intended press fit.",
    )
    ap.add_argument(
        "--gap",
        type=float,
        choices=GAPS,
        default=0.30,
        help="Vane to plate distance for verification or new assembly (mm). The replacement reference is always standard.",
    )
    args = ap.parse_args()
    if (args.replace is None) != (args.output is None):
        ap.error("--replace and --output must be used together")
    data = (
        assemble(args.mounted, args.replace, args.output, args.bore, args.gap)
        if args.replace
        else verify(args.mounted, args.bore, args.gap)
    )
    print(json.dumps(data, indent=2))
