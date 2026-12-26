"""Rebuild one unloaded, 0.97 mm bore rotor from a saved design record in mm."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import cadquery as cq

from rotor import build, dimensions


def from_record(c):
    inset = c.get("inset", 0.28)
    return replace(
        dimensions("NF34E"),
        n=c["n"],
        radius=round(c["R"] + inset, 5),
        leading=c["root"],
        lean=c["lean"],
        gap=c["gap"],
        roof=c["roof"],
        disc=c["disc_thickness"],
        blade=c["t"],
        foot=c["foot"],
        inset=inset,
        band=c["shroud"],
        band_thickness=c["band"],
        band_fillet=0.24,
        round_band_ends=bool(c["shroud"]),
        rim_corner=c.get("corner_round", 0.0),
        shoulder=tuple(c["shoulder"]),
        knee=c.get("knee", 0.38),
        nose=c.get("nose_depth", 0.60),
        bevel=c.get("bevel", 0.20),
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("record", type=Path)
    ap.add_argument("step", type=Path)
    q = ap.parse_args()
    if q.step.exists() or q.step.suffix != ".step":
        ap.error("Output must be a new .step file")
    d = from_record(json.loads(q.record.read_text()))
    solid = build(d, 0.97)
    cq.exporters.export(solid, str(q.step))
    print("Volume (mm³)", solid.Volume())
