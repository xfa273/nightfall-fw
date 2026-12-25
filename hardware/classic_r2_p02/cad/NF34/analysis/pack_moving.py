"""Validate and archive time histories from actual rotation with cyclic AMIs.

Report order components in peak amplitude, not peak-to-peak or RMS.
The last two revolutions are whole periods at each integer shaft order.
For a cyclic passage the full rotor lateral force cancels by symmetry.
The order plots also contain broadband unsteadiness and interpolation errors.
"""

import argparse
import json
import re
import zipfile
from pathlib import Path

import numpy as np
import verify_series
from pack_flow import write
from sliding import report


def harmonics(data, per_turn, rpm):
    if len(data) != per_turn * 2 or per_turn < 10:
        raise ValueError("Two complete turns required")
    amplitudes = 2.0 / len(data) * np.abs(np.fft.rfft(data, axis=0))
    for i in range(1, (per_turn + 1) // 2):
        yield {
            "order": i,
            "Hz": i * rpm / 60,
            **dict(
                zip(
                    ("pressure_Pa", "torque_mNm", "axial_N", "fx_N", "fy_N"),
                    amplitudes[2 * i],
                    strict=True,
                )
            ),
        }


def archive(out, cases):
    series, revolutions, spectrum = [], [], []
    out.mkdir(parents=True, exist_ok=True)
    matrix = {}
    with zipfile.ZipFile(
        out / "CFD-time-series.zip", "w", compression=zipfile.ZIP_DEFLATED
    ) as zipout:
        for d in cases:
            k = d.name
            c = json.loads((d / "conditions.json").read_text())
            assert c["sliding"] and c["case"] == k
            assert k not in matrix
            assert c["revs"] >= 2 and c["unsteady"] == c["revs"] * c["spr"]
            assert c["spr"] % 5 == 0
            matrix[k] = {q: c[q] for q in ("source", "revs", "spr", "mpi_ranks")}
            scheme = c.get("time_scheme", "Euler")
            assert (
                "ddtSchemes { default " + scheme + "; }"
                in (d / "system/fvSchemes").read_text()
            )
            matrix[k]["time_scheme"] = scheme
            row = report(d)
            row["time_scheme"] = scheme
            log = (d / "log").read_text()
            assert "Mesh OK" in (d / "meshlog").read_text()
            whole = bool(c.get("annulus"))
            assert whole == ("min_ami_weight_sum" in row)
            if not whole:
                row.update(min_ami_weight_sum=None, max_ami_weight_sum=None)
            for pattern, name in (
                ("Courant", "max_fluid_Co"),
                ("Mesh Courant", "max_mesh_Co"),
            ):
                values = re.findall(
                    "^" + pattern + " Number mean: [^ ]+ max: (.+)",
                    log,
                    flags=re.MULTILINE,
                )
                assert len(values) >= c["unsteady"]
                row[name] = max(map(float, values))
            series.append(row)
            post = d / "postProcessing"
            files = (
                post / "pressure/0/surfaceFieldValue.dat",
                post / "torque/0/moment.dat",
                post / "torque/0/force.dat",
            )
            for f in (*files, d / "conditions.json"):
                zipout.write(f, k + "/" + f.name)
            p, m, f = (np.loadtxt(file, ndmin=2) for file in files)
            per = c["spr"] // 5
            assert len(p) == per * c["revs"]
            mult = 1 if whole else c["n"]
            vals = np.column_stack(
                (
                    -1.2 * p[:, 1],
                    -1e3 * mult * m[:, 3],
                    mult * f[:, 3],
                    f[:, 1] if whole else np.zeros(len(p)),
                    f[:, 2] if whole else np.zeros(len(p)),
                )
            )
            for j in range(c["revs"]):
                b = vals[j * per : (j + 1) * per]
                delta = np.ptp(b, axis=0)
                revolutions.append(
                    {
                        "case": k,
                        "rev": j + 1,
                        "samples": per,
                        "suction_Pa": np.mean(b[:, 0]),
                        "shaft_mW": np.mean(b[:, 1]) * c["rpm"] * np.pi / 30,
                        "sd_Pa": np.std(b[:, 0]),
                        "sd_mW": np.std(b[:, 1]) * c["rpm"] * np.pi / 30,
                        "torque_mNm": np.mean(b[:, 1]),
                        "axial_N": np.mean(b[:, 2]),
                        "pressure_pp_Pa": delta[0],
                        "torque_pp_mNm": delta[1],
                        "axial_pp_N": delta[2],
                        "max_side_N": np.max(np.linalg.norm(b[:, 3:], axis=1)),
                    }
                )
            spectrum.extend(
                {"case": k, **component}
                for component in harmonics(vals[-2 * per :], per, c["rpm"])
            )
    write(out / "transient.csv", series)
    write(out / "per_revolution.csv", revolutions)
    write(out / "orders.csv", spectrum)
    verify_series.main(out)
    return matrix


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("cases", type=Path, nargs="+")
    a = ap.parse_args()
    archive(a.folder, a.cases)
