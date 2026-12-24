"""Re-use the five fixed reference bodies from a Nightfall 2 mounted STEP.

Coordinates in mm. Only a finished rotor may be used for the clearance checks.
The study is independent of the source SOLIDWORKS assembly.
"""

import argparse
import json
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
EXPECTED = {"Main-Plate": 0.30, "Y-Mount": 0.40, "Shaft-1x4": 0.015, "MK07-body": 1.40}


def matches(s, target):
    b = s.BoundingBox()
    actual = (b.xlen, b.ylen, b.zmin, b.zmax)
    return all(abs(x - y) < 0.0001 for x, y in zip(actual, target, strict=True))


def identify(solids):
    assert len(solids) == 6 and all(s.isValid() for s in solids)
    unused = list(solids)
    fixed = {}
    for key, (box, _) in REFERENCE.items():
        (s,) = [s for s in unused if matches(s, box)]
        fixed[key] = s
        unused.remove(s)
    (fan,) = unused
    b = fan.BoundingBox()
    assert matches(fan, (b.xlen, b.xlen, 0.30, 6.20))
    assert b.xlen <= 33.1001 and abs(b.xmin + b.xmax) < 0.0001
    assert abs(b.ymin + b.ymax) < 0.0001
    return fixed, fan


def read(path):
    return identify(cq.importers.importStep(str(path)).solids().vals())


def verify(path):
    fixed, fan = read(path)
    # A cylinder with the finish bore conservatively covers all blade angles.
    radius = fan.BoundingBox().xlen / 2
    sweep = (
        cq.Workplane("XY", origin=(0, 0, 0.30))
        .circle(radius)
        .circle(0.515)
        .extrude(5.90)
        .val()
    )
    fixed_info = {}
    for name, solid in fixed.items():
        clearance = fan.distance(solid)
        swept = sweep.distance(solid)
        assert swept > 0 and clearance > 0 and swept < clearance + 0.0001
        if name in EXPECTED:
            assert abs(clearance - EXPECTED[name]) < 0.0001
        fixed_info[name] = {
            "volume_mm3": solid.Volume(),
            "minimum_distance_mm": clearance,
            "swept_clearance_mm": swept,
            "center_mm": solid.Center().toTuple(),
        }
    return {
        "rotor_mm3": fan.Volume(),
        "rotor_center_mm": fan.Center().toTuple(),
        "rotor_diameter_mm": 2 * radius,
        "pocket_radial_clearance_mm": 17 - radius,
        "mounted_step_all_valid": True,
        "other_solids": fixed_info,
    }


def assemble(reference, part, path):
    assert not path.exists() and part.name.endswith("-Fit.step")
    fixed, _ = read(reference)
    fan = cq.importers.importStep(str(part)).solids().vals()
    assert len(fan) == 1 and fan[0].isValid()
    study = cq.Assembly(name=path.stem)
    for name, solid in fixed.items():
        study.add(solid, name=name, color=cq.Color(*REFERENCE[name][1]))
    study.add(
        fan[0].translate((0, 0, 0.30)),
        name=part.stem,
        color=cq.Color(0.04, 0.63, 0.69),
    )
    study.export(str(path))
    result = verify(path)
    assert abs(result["rotor_mm3"] / fan[0].Volume() - 1) < 1e-5
    return result


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for assembly checks.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mounted", type=Path, help="Mounted STEP to verify")
    ap.add_argument(
        "--replace", type=Path, help="Reassemble a copy using a new *-Fit.step"
    )
    ap.add_argument("--output", type=Path, help="New STEP path for --replace")
    args = ap.parse_args()
    if (args.replace is None) != (args.output is None):
        ap.error("--replace and --output must be used together")
    data = (
        assemble(args.mounted, args.replace, args.output)
        if args.replace
        else verify(args.mounted)
    )
    print(json.dumps(data, indent=2))
