"""Audit axial angular momentum over a further revolution in a periodic case.

The whole sector repeats n times. On open faces integrate the absolute
angular momentum transported by the relative flux. Compare the mean
torque with the fixed walls, exhaust and change in the fluid inventory.
The residual includes omitted open-face stress, the discrete flux scheme,
and time/mesh errors. Torque used by the motor comes from the original
force history; this audit does not change it.
"""

import argparse
import json
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from aeroload import values
from pack_flow import write
from passage_history import sample
from walls import RHO, patch, side


def times(case):
    return sorted(
        (t for t in case.glob("0.*") if t.is_dir()), key=lambda t: float(t.name)
    )


def advance(src, case, samples, outer, spr):
    c = json.loads((src / "conditions.json").read_text())
    assert not (c.get("annulus") or c.get("gas") or c.get("tet_mm"))
    assert c["unsteady"] > 0 and np.isclose(c["periods"], round(c["periods"]))
    repeat = c["n"]
    period = 60 / c["rpm"]
    spr = spr or round(period / c["dt"])
    assert spr % samples == 0 and spr % 5 == 0 and outer >= 1
    finished = times(src)
    if not finished:
        raise ValueError(f"{src.name}: no final field for the continuation")
    latest = finished[-1]
    start = float(latest.name)
    assert np.isclose(start, c["periods"] * period, rtol=1e-5)
    for key in ["constant", "system", latest.name]:
        shutil.copytree(src / key, case / key)
    f = case / "system/controlDict"
    text = re.sub(r"endTime [^;]+;", f"endTime {start + period:.14g};", f.read_text())
    text = re.sub(r"deltaT [^;]+;", f"deltaT {period / spr:.14g};", text)
    text = text.replace(
        f"writeInterval {c['unsteady']};",
        f"writeInterval {spr // samples};\ntimePrecision 11;",
    )
    text = text.replace("writeInterval 5;", "writeInterval 1;")
    receiver = text.split("\n    torque", 1)[1].split("\n    pressure", 1)[0]
    assert "patches (rotor);" in receiver and "timePrecision " in text
    text = text.replace(
        "\n    pressure",
        "\n    receiver"
        + receiver.replace("patches (rotor);", "patches (stationary);")
        + "\n    pressure",
    )
    f.write_text(text)
    f = case / "system/fvSolution"
    assert "nOuterCorrectors 1;" in f.read_text()
    f.write_text(
        f.read_text().replace("nOuterCorrectors 1;", f"nOuterCorrectors {outer};")
    )
    with (case / "log").open("w") as fp:

        def run(cmd):
            subprocess.run(cmd, check=True, stdout=fp, stderr=subprocess.STDOUT)

        run(["pimpleFoam", "-case", str(case)])
        run(
            [
                "postProcess",
                "-case",
                str(case),
                "-time",
                latest.name + "," + times(case)[-1].name,
                "-funcs",
                "(writeCellCentres writeCellVolumes)",
            ]
        )
    return period, repeat, spr, bool(c.get("sliding"))


def angular_inventory(step, repeat):
    volume = values(step / "V")
    center = values(step / "C").reshape(-1, 3)
    vel = values(step / "U").reshape(-1, 3)
    return RHO * repeat * np.sum(volume * np.cross(center, vel)[:, 2])


def open_faces(step, repeat, coords, theta):
    rot = np.array([[np.cos(theta), np.sin(theta)], [-np.sin(theta), np.cos(theta)]])
    record = {}
    for name, centers in coords.items():
        pos = centers.copy()
        pos[:, :2] = pos[:, :2] @ rot
        phi = patch(step / "phi", name, len(centers))
        u = patch(step / "U", name, len(centers)).reshape(-1, 3)
        assert len(centers) == len(phi) == len(u)
        record[name + "_L_min"] = repeat * 60000 * phi.sum()
        record[name + "_flux_mNm"] = (
            1000 * repeat * RHO * np.sum(phi * np.cross(pos, u)[:, 2])
        )
    return record


def measure(case, name, period, repeat, spr, rotating, samples, outer):
    steps = times(case)
    assert len(steps) == samples + 1
    start = float(steps[-1].name) - period
    assert np.isclose(start, float(steps[0].name), rtol=1e-5)
    elapsed = float(steps[-1].name) - start
    assert np.isclose(elapsed, period)
    storage = (
        1000
        * (angular_inventory(steps[-1], repeat) - angular_inventory(steps[0], repeat))
        / elapsed
    )
    centers = {
        key: side(case / "constant/polyMesh", key)[1] for key in ("inlet", "outlet")
    }

    def data(key, file="moment.dat"):
        values = np.loadtxt(next((case / "postProcessing" / key).glob("*/" + file)))
        assert len(values) == spr
        assert np.allclose(
            values[:, 0] - start, np.arange(1, spr + 1) * period / spr, atol=1e-10
        )
        return values.reshape(samples, -1, values.shape[1]).mean(axis=1)

    shaft = -1000 * repeat * data("torque")[:, 3]
    fixed = 1000 * repeat * data("receiver")[:, 3]
    pressure = -RHO * data("pressure", "surfaceFieldValue.dat")[:, 1]
    series = []
    for j, step in enumerate(steps[1:]):
        u = (float(step.name) - start) / period
        assert abs(u - (j + 1) / samples) < 1e-6
        theta = 2 * np.pi * float(step.name) / period if rotating else 0.0
        series.append(
            dict(
                case=name,
                spr=spr,
                outer=outer,
                fraction=u,
                shaft_mNm=shaft[j],
                receiver_mNm=fixed[j],
                suction_Pa=pressure[j],
                **open_faces(step, repeat, centers, theta),
            )
        )
    avg = {k: np.mean([v[k] for v in series]) for k in list(series[0])[4:]}
    residual = (
        avg["shaft_mNm"]
        - avg["receiver_mNm"]
        - avg["inlet_flux_mNm"]
        - avg["outlet_flux_mNm"]
        - storage
    )
    return dict(
        case=name,
        spr=spr,
        outer=outer,
        samples=samples,
        **avg,
        storage_mNm=storage,
        residual_mNm=residual,
        residual_pct=100 * residual / avg["shaft_mNm"],
    ), series


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("sources", type=Path, nargs="+")
    ap.add_argument("--samples", type=int, default=105)
    ap.add_argument("--outer", type=int, default=1)
    ap.add_argument("--spr", type=int)
    ap.add_argument("--scratch", type=Path)
    args = ap.parse_args()
    args.folder.mkdir(parents=True, exist_ok=True)
    rows, details = [], []
    for src in args.sources:
        print("start", src.name, flush=True)
        with tempfile.TemporaryDirectory(dir=args.scratch) as scratch:
            case = Path(scratch)
            try:
                params = advance(src, case, args.samples, args.outer, args.spr)
                row, series = measure(case, src.name, *params, args.samples, args.outer)
                sample(
                    src,
                    case,
                    args.folder / src.name,
                    times(case)[1:],
                    [r["fraction"] for r in series],
                )
            except Exception:
                if (case / "log").exists():
                    print((case / "log").read_text()[-1300:])
                raise
            print(row, flush=True)
            rows.append(row)
            details += series
        write(args.folder / "turn_balance.csv", rows)
        write(args.folder / "turn_history.csv", details)


if __name__ == "__main__":
    main()
