"""W011 running clearance versus initial separation of the forward support.

Hold the W011 pressure field, shaft force and speed fixed. Change only the
small-displacement response of the Y mount. Load here is the last turn
mapped to the rotating solid, not the two-turn torque/pressure average.

Linear extrema over the deformed nodal (radius, z) section are preserved
by its convex hull. At each tilt this gives the same conservative full
floor-plane and radial limits as coupling.deformed, for all wheel phases.
No readjustment of aerodynamic load, bearing play, base flexure or runout.
"""

import argparse
import json
from collections import defaultdict
from itertools import product
from math import cos, isclose, sin
from pathlib import Path

import numpy as np
from contact_gap import data
from electrical import save
from scipy.spatial import ConvexHull

POINTS = {
    "DWPLiftA": (32971, 0.30),
    "DWPHeatA": (49866, 0.30),
    "DWPHeatG25B": (49866, 0.25),
    "DWP55Gap30B": (55000, 0.30),
    "DWP55Gap25B": (55000, 0.25),
    "DWPBoundA": (56502, 0.30),
}
ROTOR = (75, 102)
MOUNT = (155, 190, 270)
GAPS = tuple(i / 100 for i in sorted([*range(0, 51, 2), 5, 15, 25, 35, 45, 60, 100]))


def hull(nodes):
    sample = np.asarray(nodes, dtype=float)
    if (
        sample.ndim != 2
        or sample.shape[1] != 2
        or len(sample) < 3
        or not np.all(np.isfinite(sample))
        or np.any(sample[:, 0] <= 0)
    ):
        raise ValueError("Need deformed radii and elevations in mm")
    return sample[ConvexHull(sample).vertices]


def bounds(points, gap, drop, angle, pad):
    """All phases, and angular displacement relative to the motor seat."""
    r, z = np.asarray(points, dtype=float).T
    if not (0 < gap < 0.6 and 0 <= angle < 0.10 and 0 <= drop < 1 and 0 <= pad < 1):
        raise ValueError("Invalid placement or support response")
    lever = 7.6 - (z + gap)
    floor = 7.6 - drop - lever * cos(angle) - r * sin(angle)
    side = 17 - r - np.abs(lever) * sin(angle)
    top = 6.6 - gap - z.max() - pad
    return {
        "floor_mm": float(floor.min()),
        "side_mm": float(side.min()),
        "top_to_pad_mm": float(top),
        "min_gap_mm": float(min(floor.min(), side.min(), top)),
        "floor_critical_radius_mm": float(r[floor.argmin()]),
    }


def inputs(root):
    x = root / "Moving"
    tables = data(x / "Placement/stress.csv") + data(
        x / "OperatingPoints/stress_check.csv"
    )
    chosen = [r for r in tables if r["case"] in POINTS]
    ids = {(r["case"], int(r["mesh_um"])): r for r in chosen}
    if len(ids) != len(chosen) or set(ids) != set(product(POINTS, ROTOR)):
        raise ValueError("Missing or duplicated W011 structural solution")
    cases = json.loads((root / "cases.json").read_text())
    for (k, h), r in ids.items():
        rpm, gap = POINTS[k]
        field = r["field"]
        src = cases["spin"][field]
        base = cases["structure"][src["source"]]
        if not (
            field == f"NLAAvg{k}h{h}n{rpm // 100}"
            and src["rpm"] == rpm == int(r["rpm"])
            and base["geometry"]["n"] == 14
            and base["h"] == h / 1000
            and base["load"] == "Avg" + k + ".csv"
            and base.get("build_gap_mm", 0.30) == gap
            and src["air_scale"] == src["modulus_GPa"] == 1
            and src["interference_diametral_um"] == 0
            and isclose(
                float(ids[k, 75]["thrust_N"]), float(r["thrust_N"]), abs_tol=1e-8
            )
        ):
            raise ValueError(f"Unexpected W011 condition at {field}")
    return ids


def export_hulls(folder, ids, fields):
    rows = []
    for (k, h), r in ids.items():
        field = r["field"]
        with np.load(fields / (field + ".npz"), allow_pickle=False) as f:
            if not (
                bool(f["cyclic"])
                and f["sector_copies"] == 14
                and f["rpm"] == POINTS[k][0]
            ):
                raise ValueError("Unexpected sector or speed")
            x, y, z = f["xyz_mm"] + f["displacement_mm"]
            values = np.column_stack((np.hypot(x, y), z))
            section = hull(values)
            if not isclose(z.max(), 5.90, abs_tol=0.005):
                raise ValueError("Wrong datum")
            for tilt in (0, 0.001, 0.004, 0.01, 0.02):
                args = (POINTS[k][1], 0.10, tilt, 0.001)
                a, b = (bounds(pts, *args) for pts in (section, values))
                if not all(
                    isclose(a[p], b[p], abs_tol=2e-10)
                    for p in ("floor_mm", "side_mm", "top_to_pad_mm")
                ):
                    raise ArithmeticError("Section lost a limiting vertex")
            rows.extend(
                {"field": field, "radius_mm": r0, "z_mm": z0} for r0, z0 in section
            )
    save(folder / "spacer_profiles.csv", rows)


def contact_data(root, ids):
    from contact import solve

    forces = [float(ids[k, 75]["thrust_N"]) for k in POINTS]
    for h in MOUNT:
        yield from solve(
            root / "Structure/Support/Y-Mount.step", h / 1000, forces, GAPS
        )


def group_loads(rows, ids):
    contacts = defaultdict(list)
    for r in rows:
        force = float(r["thrust_N"])
        options = [
            k for k in POINTS if abs(float(ids[k, 75]["thrust_N"]) - force) < 1e-7
        ]
        if len(options) != 1 or not (
            abs(float(r["residual_N"])) < 1e-7
            and float(r["min_separation_mm"]) >= -1e-7
            and float(r["E_GPa"]) == 20
            and float(r["sheet_mm"]) == 1
            and 0 <= float(r["front_reaction_N"]) < force
        ):
            raise ValueError("Invalid load or compression-only support")
        contacts[options[0]].append(r)
    for k in POINTS:
        items = contacts[k]
        pairs = {(1000 * float(r["mesh_mm"]), float(r["spacer_gap_mm"])) for r in items}
        if len(pairs) != len(items) or pairs != set(product(MOUNT, GAPS)):
            raise ValueError("Incomplete support mesh or separation sweep")
    return contacts


def summarise(records):
    idx = defaultdict(list)
    for r in records:
        idx[r["case"], r["mode"], r["spacer_gap_mm"]].append(r)
    for (name, mode, g), rows in idx.items():
        required = len(ROTOR) * (len(MOUNT) if mode == "contact" else 1)
        if len(rows) != required:
            raise ValueError("Unpaired rotor or mount solutions")
        low = min(rows, key=lambda r: r["min_gap_mm"])
        high = max(rows, key=lambda r: r["min_gap_mm"])
        yield {
            "case": name,
            "rpm": POINTS[name][0],
            "build_gap_mm": POINTS[name][1],
            "mode": mode,
            "spacer_gap_mm": g,
            "comparisons": len(rows),
            "thrust_N": low["thrust_N"],
            "worst_gap_mm": low["min_gap_mm"],
            "largest_gap_mm": high["min_gap_mm"],
            "remaining_above_010_mm": low["min_gap_mm"] - 0.10,
            "floor_ge_010": min(r["floor_mm"] for r in rows) >= 0.10,
            "all_clearances_ge_010": low["min_gap_mm"] >= 0.10,
            "peak_MPa": max(r["stress_MPa"] for r in rows),
            "limiting_mount_um": low["mount_um"],
            "limiting_rotor_um": low["rotor_um"],
        }


def support_states(linear, contacts, force):
    for mode, m in linear.items():
        yield (
            mode,
            round(1000 * m["mesh_mm"]),
            None,
            m["down_mm_N"] * force,
            m["tilt_rad_N"] * force,
            m["pad_deviation_mm_N"] * force,
            None,
        )
    for r in contacts:
        yield (
            "contact",
            round(1000 * float(r["mesh_mm"])),
            float(r["spacer_gap_mm"]),
            float(r["pad_drop_mm"]),
            float(r["tilt_rad"]),
            float(r["pad_deviation_mm"]),
            float(r["front_reaction_N"]),
        )


def study(root, fields=None, recompute=False):
    folder = root / "Moving/Placement"
    ids = inputs(root)
    if fields:
        export_hulls(folder, ids, fields)
    if recompute:
        save(folder / "spacer_contacts.csv", list(contact_data(root, ids)))
    contacts = group_loads(data(folder / "spacer_contacts.csv"), ids)
    profiles = defaultdict(list)
    for r in data(folder / "spacer_profiles.csv"):
        profiles[r["field"]].append((float(r["radius_mm"]), float(r["z_mm"])))
    if set(profiles) != {r["field"] for r in ids.values()}:
        raise ValueError("Unmatched rotor sections")
    linear = {}
    for label, stem in (("fixed", "br07"), ("free", "br04")):
        mount = json.loads((root / f"Structure/Support/{stem}.json").read_text())
        if mount["front_bond"] != (label == "fixed"):
            raise ValueError("Check support restraint")
        linear[label] = mount
    details = []
    for k, (rpm, gap) in POINTS.items():
        force = float(ids[k, 75]["thrust_N"])
        for h in ROTOR:
            row = ids[k, h]
            section = hull(profiles[row["field"]])

            for mode, mesh, g, d, t, p, reaction in support_states(
                linear, contacts[k], force
            ):
                check = bounds(section, gap, d, t, p)
                if mode == "fixed" and not isclose(
                    check["min_gap_mm"], float(row["min_gap_mm"]), abs_tol=2e-7
                ):
                    raise ArithmeticError("Did not reproduce installed clearance")
                details.append(
                    {
                        "case": k,
                        "rpm": rpm,
                        "build_gap_mm": gap,
                        "rotor_um": h,
                        "mode": mode,
                        "mount_um": mesh,
                        "spacer_gap_mm": g,
                        "thrust_N": force,
                        "front_reaction_N": reaction,
                        "mount_drop_mm": d,
                        "tilt_rad": t,
                        "pad_deviation_mm": p,
                        "stress_MPa": float(row["stress_MPa"]),
                        **check,
                    }
                )

    rows = list(summarise(details))
    save(folder / "spacer_detail.csv", details)
    save(folder / "spacer.csv", rows)
    print(len(details), "support cases", len(rows), "summaries")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument(
        "--fields", type=Path, help="Regenerate convex sections from W011 spin NPZs"
    )
    p.add_argument(
        "--recompute", action="store_true", help="Rerun three Y-mount contact grids"
    )
    study(**vars(p.parse_args()))
