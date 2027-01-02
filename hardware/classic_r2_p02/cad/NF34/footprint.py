"""Sensitivity of the sealed area to an assumed skirt inset. Units mm, Pa, gf."""

import argparse
import csv
from pathlib import Path

import cadquery as cq
import shapely
from shapely.geometry import Point, Polygon

from mounted import read


def footprint(plate):
    """Keep the rear cutout vented, with the eye and small fasteners inside."""
    bottom = max(plate.Faces(), key=lambda f: f.Area())
    assert abs(bottom.Center().z + 0.40) < 1e-5

    def area(w):
        return cq.Face.makeFromWires(w).Area()

    def points(w):
        return [v.toTuple()[:2] for v in w.sample(0.001)[0]]

    outer = bottom.outerWire()
    rear = max(bottom.innerWires(), key=area)
    assert abs(area(rear) - 444.075) < 0.005
    section = Polygon(points(outer), holes=[points(rear)])
    assert section.is_valid and abs(section.area - area(outer) + area(rear)) < 0.1
    return section


def study(reference, output, pressure, force):
    fixed, _ = read(reference)
    plate = footprint(fixed["Main-Plate"])
    eye = Point(0, 0)
    output.mkdir(parents=True)
    with (output / "footprint.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            ("inset_mm", "area_cm2", "target_gf", "required_Pa", "input_Pa", "force_gf")
        )
        for margin in [0, 1, 1.5, 2, 2.5, 3, 3.5, 4, 5]:
            inset = plate.buffer(-margin, quad_segs=32)
            # Disconnected strips outside the chamber do not see suction.
            (profile,) = [p for p in shapely.get_parts(inset) if p.contains(eye)]
            cm2 = profile.area / 100
            writer.writerow(
                (
                    margin,
                    round(cm2, 4),
                    force,
                    round(force * 98.0665 / cm2, 2),
                    pressure,
                    round(pressure * cm2 / 98.0665, 2),
                )
            )
            (output / f"inset-{margin}mm.json").write_text(shapely.to_geojson(profile))


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable Python assertions for the footprint study.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reference", type=Path, help="Nightfall 2 mounted STEP")
    ap.add_argument("output", type=Path, help="New folder for CSV and contours in mm")
    ap.add_argument("--pressure", type=float, default=1300)
    ap.add_argument("--force", type=float, default=400)
    study(**vars(ap.parse_args()))
