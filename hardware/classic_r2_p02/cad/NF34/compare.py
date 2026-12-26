"""Compare sections of the master and a re-exported native SOLIDWORKS assembly."""

import argparse
import json
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from shapely import hausdorff_distance
from shapely.geometry import MultiLineString

from mounted import read

DEFLECTION = 0.00035  # target polyline chord error, mm


def section(part, z):
    normal = gp_Dir(0, 0, 1) if z is not None else gp_Dir(1, 0, 0)
    plane = gp_Pln(gp_Pnt(0, 0, z or 0.0), normal)
    cut = BRepAlgoAPI_Section(part.wrapped, plane, False)
    cut.Approximation(True)
    cut.Build()
    assert cut.IsDone()
    edges = TopExp_Explorer(cut.Shape(), TopAbs_EDGE)
    pieces = []
    while edges.More():
        edge = TopoDS.Edge_s(edges.Current())
        curve = BRepAdaptor_Curve(edge)
        samples = GCPnts_QuasiUniformDeflection(curve, DEFLECTION)
        assert samples.IsDone()
        pts = np.array(
            [samples.Value(i).Coord() for i in range(1, samples.NbPoints() + 1)]
        )
        pieces.append(pts[:, [0, 1] if z is not None else [1, 2]])
        edges.Next()
    assert pieces
    return MultiLineString(pieces)


def compare(name, study, sw_file):
    fixed, master = read(study)
    sw_fixed, native = read(sw_file)
    report = {
        "label": name,
        "master_mm3": master.Volume(),
        "native_step_mm3": native.Volume(),
        "max_reference_volume_difference_mm3": max(
            abs(sw_fixed[k].Volume() - b.Volume()) for k, b in fixed.items()
        ),
        "section_polyline_deflection_mm": DEFLECTION,
        "sections": [],
    }
    heights = {
        "NF314": [0.34, 0.55, 0.80, 0.95, 1.32, 2.42, 3.60, 5.60],
        "NF294": [0.34, 0.55, 0.80, 0.95, 1.32, 2.42, 3.60, 5.60],
        "NF34C184": [0.34, 0.60, 0.90, 1.25, 1.71, 2.42, 3.60, 5.60],
        "NF34W011": [0.34, 0.55, 0.81, 1.01, 1.37, 2.42, 3.60, 5.60],
        "NF34C": [0.34, 0.55, 0.80, 0.95, 1.32, 2.42, 3.60, 5.60],
        "NF34P": [0.34, 0.55, 0.80, 0.95, 1.32, 2.42, 3.60, 5.60],
        "NF34U": [0.45, 1.05, 1.27, 1.42, 1.90, 2.42, 3.60, 5.60],
        "NF34E": [0.45, 0.94, 1.10, 1.30, 1.73, 2.42, 3.60, 5.60],
        "NF34S": [0.45, 1.15, 1.63, 2.18, 2.41, 2.90, 3.60, 5.60],
    }
    for z in [*heights[name], None]:
        a = section(master, z)
        b = section(native, z)
        report["sections"].append(
            {
                "plane": f"Z={z:.2f}" if z is not None else "X=0",
                "length_master_mm": a.length,
                "length_sw_mm": b.length,
                "sampled_hausdorff_mm": float(hausdorff_distance(a, b)),
            }
        )
    return report


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions for section comparison.")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "name",
        choices=[
            "NF34C184",
            "NF34W011",
            "NF34C",
            "NF34P",
            "NF34U",
            "NF34S",
            "NF34E",
            "NF314",
            "NF294",
        ],
    )
    ap.add_argument("study", type=Path)
    ap.add_argument("sw_step", type=Path)
    args = ap.parse_args()
    print(
        json.dumps(
            compare(args.name, args.study, args.sw_step), indent=2, allow_nan=False
        )
    )
