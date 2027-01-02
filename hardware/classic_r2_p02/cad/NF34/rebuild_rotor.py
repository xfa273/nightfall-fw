"""Rebuild one comparison rotor from its archived geometry and verify inertia.

The Analysis/Comparison/Rotors records belong to the calculation package.
Write only to a new folder. This script has no printer or hardware interface.
"""

import argparse
import json
import math
import re
from dataclasses import asdict
from pathlib import Path

from production import BORE, MODELS, Dimensions, make


def read_rotor(analysis, code):
    open_rotors = ("M150", "M160", "W010", "W011", "W071", "D0T68")
    if not re.fullmatch(r"[CU][1-9]\d{2}", code) and code not in open_rotors:
        raise ValueError("Use the geometry column of rotor_limits.csv")
    source = analysis / "Comparison/Rotors" / (code + ".json")
    rec = json.loads(source.read_text())
    label = rec["part"].removesuffix("-097")
    shape = rec["dimensions_mm"].copy()
    shape["shoulder"] = tuple(shape["shoulder"])
    d = Dimensions(**shape)
    if not (
        label + "-097" == rec["part"]
        and re.fullmatch(r"NF[0-9A-Z]+", label)
        and rec["nominal_bore_mm"] == BORE
        and rec["design"] == code
        and rec["vane_count"] == d.n
        and d.gap == 0.30
        and d.top == 6.2
        and d.radius <= 16.55
        and d.top > d.roof + d.disc + d.shoulder[0]
        and d.blade >= 0.6
        and d.disc >= 0.6
        and 8 <= d.n <= 18
        and not d.band
        and (d.rim_corner == 0 if code in open_rotors else d.rim_corner > 0)
        and len(d.shoulder) == 4
        and d.hub == 2.10
        and math.isclose(2 * d.radius, rec["diameter_mm"], abs_tol=1.0e-4)
        and math.isclose(d.top - d.gap, rec["height_mm"], abs_tol=1.0e-4)
    ):
        raise ValueError("Check part identifier and pocket dimensions")
    if label in MODELS and MODELS[label] != (code, d):
        raise ValueError("The main print geometry has changed")
    if code.startswith("U"):
        expected = f"NF{round(d.radius * 20)}"
        if not math.isclose(d.roof - d.gap, 0.75):
            expected += f"H{round(100 * (d.roof - d.gap)):03d}"
        if label != expected:
            raise ValueError("Check the diameter and height label")
    if code in ("C140", "M150") and label not in MODELS:
        raise ValueError("Missing prototype identifier")
    if (
        not code.startswith("U")
        and code not in ("C140", "M150")
        and label != "NF34" + code
    ):
        raise ValueError("Check the blade variant label")
    return label, d, rec


def rebuild(analysis, code, output, reference=None):
    label, d, old = read_rotor(analysis, code)
    make(output, reference, design=d, key=code, name=label)
    p = output / "Checks/print.json"
    fresh = json.loads(p.read_text())
    if fresh["dimensions_mm"] != json.loads(json.dumps(asdict(d))):
        raise ArithmeticError("Output geometry and record differ")
    for k in ("integrated_volume_mm3", "mass_g", "polar_kg_m2"):
        if not math.isclose(old[k], fresh[k], rel_tol=1.0e-5, abs_tol=0):
            raise ArithmeticError(f"{code} changed {k} by more than 10 ppm")
    print("Inertia and dimensions verified", code, flush=True)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions to validate the rotor")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("analysis", type=Path)
    ap.add_argument("code")
    ap.add_argument("output", type=Path)
    ap.add_argument("--reference", type=Path)
    rebuild(**vars(ap.parse_args()))
