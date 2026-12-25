"""Pair finite-rotation mesh sensitivities at an unchanged air load.

Compare both a local maximum and a percentile over element count. Neither
is a material allowable. Never use a stress ratio to scale pressure: the
mounted limits at both resolutions are independent interpolations.
"""

import argparse
import json
from math import isclose
from pathlib import Path

from contact_gap import data
from electrical import save
from mounted_sweep import RPM_K
from selection import read


def paired_peak(config, records, code, n):
    load = f"N{code}R{n}"
    rows = []
    geometry = None
    for mesh in (102, 75):
        source = f"A{load}h{mesh}"
        spec = config[source]
        r = records[f"NL{source}n{n * 10}"]
        if not (
            r["source"] == source
            and spec["load"] == load + ".csv"
            and isclose(spec["h"], mesh / 1000, abs_tol=1e-8)
            and (geometry is None or spec["geometry"] == geometry)
            and float(r["rpm"]) == n * 1000
            and float(r["modulus_GPa"]) == float(r["air_scale"]) == 1
            and float(r["interference_diametral_um"]) == 0
            and 0 < float(r["p999_MPa"]) <= float(r["peak_MPa"])
            and float(r["residual_N"]) < 1e-6
        ):
            raise ValueError(
                "Mesh comparison needs the same rotor, loading and material: " + source
            )
        geometry = spec["geometry"]
        rows.append(r)
    low, fine = rows
    if not (
        int(low["tets"]) < int(fine["tets"])
        and isclose(float(low["load_N"]), float(fine["load_N"]), rel_tol=1e-5)
    ):
        raise ValueError("Mismatched cell count or air load for " + load)
    out = {
        "geometry": code,
        "rpm": n * 1000,
        "source": load,
        "load_N": float(low["load_N"]),
    }
    for k in (
        "tets",
        "peak_MPa",
        "p999_MPa",
        "peak_hub_MPa",
        "max_up_mm",
        "radius_growth_mm",
    ):
        a, b = float(low[k]), float(fine[k])
        out["base_" + k] = a
        out["fine_" + k] = b
        out["change_pct_" + k] = 100 * (b / a - 1) if a else None
    return out


def paired_limits(a, b):
    ids = (
        "geometry",
        "support",
        "hz",
        "ceiling_A",
        "reserve_mm",
        "stress_cap_MPa",
        "CdA_mm2",
    )
    out = {k: a[k] for k in ids}
    if any(a[k] != b[k] for k in (*ids, "drive_reason")) or not all(
        isclose(float(a[k]), float(b[k]), rel_tol=1e-7)
        for k in ("drive_Pa", "drive_rpm")
    ):
        raise ValueError("Different drive settings or estimates")
    for label, r in (("base", a), ("fine", b)):
        if (not r["rpm"]) != (not r["pa"]):
            raise ValueError("Missing pressure or speed")
        out[label + "_active"] = r["active"]
        for k in (
            "rpm",
            "pa",
            "rms_A",
            "stress_MPa",
            "floor_mm",
            "side_mm",
            "top_to_pad_mm",
        ):
            out[label + "_" + k] = float(r[k]) if r[k] else None
    for k in ("rpm", "pa", "rms_A"):
        out["change_pct_" + k] = (
            100 * (float(b[k]) / float(a[k]) - 1) if a[k] and b[k] else None
        )
    return out


def compare(root, codes, strict=False):
    config = json.loads((root / "cases.json").read_text())["structure"]
    records = read(root / "Structure/finite_rotation.csv")
    folder = root / "Moving/Families"
    if not codes or len(set(codes)) != len(codes):
        raise ValueError("Supply rotor codes once")
    speeds = RPM_K if strict else (54,)
    peaks = [paired_peak(config, records, k, n) for k in codes for n in speeds]
    save(root / "Structure/refinement.csv", peaks)
    if strict:
        base, fine = (
            [r for r in data(folder / file) if r["geometry"] in codes]
            for file in ("mounted_limits.csv", "mounted_fine_limits.csv")
        )
        if len(base) != 64 * len(codes) or len(fine) != len(base):
            raise ValueError("Incomplete mounted limits")

        def index(rows):
            table = {
                tuple(
                    row[k]
                    for k in (
                        "geometry",
                        "support",
                        "hz",
                        "stress_cap_MPa",
                        "reserve_mm",
                    )
                ): row
                for row in rows
            }
            if len(table) != len(rows) or {key[0] for key in table} != set(codes):
                raise ValueError("Duplicate or incomplete combinations")
            return table

        a, b = index(base), index(fine)
        limits = [paired_limits(v, b[k]) for k, v in a.items()]
        save(folder / "refinement_limits.csv", limits)
    print(len(peaks), "matched mesh pairs across", len(codes), "rotors")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("codes", nargs="+")
    ap.add_argument(
        "--strict",
        action="store_true",
        help="Check seven speeds plus the two mounted limits tables",
    )
    compare(**vars(ap.parse_args()))
