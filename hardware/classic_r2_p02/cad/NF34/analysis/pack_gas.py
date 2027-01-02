"""Audit perfect-gas runs and collect the pressure, load and mass histories."""

import argparse
import json
import zipfile
from pathlib import Path

import numpy as np
from gas import P_AMBIENT, report
from pack_flow import write


def archive(root, dest):
    dest.mkdir(parents=True, exist_ok=True)
    turn_rows, rows, matrix = [], [], {}
    with zipfile.ZipFile(
        dest / "series.zip", "w", compression=zipfile.ZIP_DEFLATED
    ) as z:
        for case in sorted(root.glob("*/conditions.json")):
            d = case.parent
            c = json.loads(case.read_text())
            if not c.get("gas"):
                continue
            r = report(d)
            n = int(c["n"])
            wall = c.get("wall_K")
            matrix[d.name] = {
                "source": c["source"],
                "spr": c["spr"],
                "revs": c["revs"],
                "wall_K": wall,
                "moving_grid": bool(c.get("gas_moving")),
            }
            series = {}
            for k, tag in [
                ("pressure", "surfaceFieldValue"),
                ("flux_inlet", "surfaceFieldValue"),
                ("flux_outlet", "surfaceFieldValue"),
                ("torque", "moment"),
                ("torque", "force"),
            ]:
                src = d / "postProcessing" / k / "0" / (tag + ".dat")
                key = k if k != "torque" else tag
                series[key] = np.loadtxt(src)
                z.write(src, d.name + "/" + key + ".dat")
            z.write(case, d.name + "/conditions.json")
            t = series["pressure"][:, 0]
            assert np.allclose(
                t, c["dt"] * np.arange(5, 1 + c["unsteady"], 5), rtol=6e-6
            )
            for v in series.values():
                assert np.array_equal(v[:, 0], t) and np.isfinite(v).all()
            p = P_AMBIENT - series["pressure"][:, 1]
            torque = -1000 * n * series["moment"][:, 3]
            force = n * series["force"][:, 3]
            inlet = -1000 * n * series["flux_inlet"][:, 1]
            outlet = 1000 * n * series["flux_outlet"][:, 1]
            step = c["spr"] // 5
            for j in range(c["revs"]):
                sl = slice(j * step, (j + 1) * step)
                turn_rows.append(
                    {
                        "case": d.name,
                        "turn": j + 1,
                        "time_ms": 1e3 * t[sl][-1],
                        "suction_Pa": np.mean(p[sl]),
                        "torque_mNm": np.mean(torque[sl]),
                        "axial_N": np.mean(force[sl]),
                        "in_g_s": np.mean(inlet[sl]),
                        "out_g_s": np.mean(outlet[sl]),
                        "net_g_s": np.mean(outlet[sl] - inlet[sl]),
                    }
                )
            for key in ("suction_Pa", "torque_mNm", "axial_N", "net_g_s"):
                assert np.isclose(r[key], np.mean([z[key] for z in turn_rows[-2:]]))
            rows.append(
                {
                    **r,
                    "revs": c["revs"],
                    "steps_per_turn": c["spr"],
                    "elapsed_ms": t[-1] * 1000,
                    "wall_K": wall,
                    "net_over_in_percent": 100 * r["net_g_s"] / r["in_g_s"]
                    if r["in_g_s"] > 0
                    else None,
                }
            )
    if not rows:
        raise ValueError("No gas cases")
    write(dest / "summary.csv", rows)
    write(dest / "turns.csv", turn_rows)
    return matrix


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    print(json.dumps(archive(args.root, args.output), indent=2))
