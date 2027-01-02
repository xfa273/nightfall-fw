"""Replay one RMS-limited fan study. Read parameters only from the case matrix.

CAD generation and Gmsh run in separate processes so they need not load
different versions of Open Cascade into one address space.
"""

import argparse
import json
import re
import subprocess
import sys
from pathlib import Path

from evaluate import result
from passage import mesh, setup
from reproduce import run, solve
from unsteady import prepare


def build_flow(c, name, root, prepare_only=False):
    d = root / ("pre_" + name)
    dest = root / name
    spec = {**c, "case": d}
    ranks = spec.get("mpi_ranks", 1)
    if dest.exists() or d.exists():
        raise FileExistsError(name)
    d.mkdir(parents=True)
    mesh(**spec)
    setup(**spec)
    (d / "conditions.json").write_text(json.dumps(spec, indent=2, default=str))
    if prepare_only:
        return
    run(d, "checkMesh", "meshlog")
    solve(d, "simpleFoam", ranks)
    dt = 60 / spec["rpm"] / spec["spr"]
    prepare(d, dest, dt, spec["revs"] * spec["spr"])
    solve(dest, "pimpleFoam", ranks)
    print(json.dumps(result(dest), indent=2))


def build_structure(c, name, root, base, prepare_only=False):
    d = root / name
    d.mkdir(parents=True)
    step = d / (name + ".step")
    cfg = d / "geometry.json"
    cfg.write_text(json.dumps(c["geometry"], indent=2))
    script_dir = Path(__file__).resolve().parent

    subprocess.run(
        [sys.executable, str(script_dir.parent / "trial.py"), str(cfg), str(step)],
        check=True,
    )
    if prepare_only:
        return
    args = [
        sys.executable,
        str(script_dir / "fea.py"),
        str(step),
        "--h",
        str(c["h"]),
        "--rpm",
        str(c["rpm"]),
        "--bore",
        "0.97",
        "--cyclic",
        "--vanes",
        str(c["geometry"]["n"]),
        "--output",
        str(d / (name + ".npz")),
    ]
    args.extend(["--offset-deg", str(c.get("offset_deg", 0))])
    args.extend(["--build-gap-mm", str(c.get("build_gap_mm", 0.30))])
    if c.get("load"):
        load = Path(c["load"])
        if load.suffix != ".csv" or load.name != str(load):
            raise ValueError("Expected a load filename")
        args.extend(["--load-map", str(base / "Structure/Loads" / load)])
    else:
        args.extend(["--pressure", str(c["pressure"])])
    subprocess.run(args, check=True)


def build_tetra(table, c, base, dest, prepare_only=False):
    import cad_flow

    source = c["source"]
    code = c["nominal_key"]
    if (
        source not in table["flow"]
        or not re.fullmatch(r"[A-Z0-9]+", code)
        or table["flow"][source]["nominal_key"] != code
    ):
        raise ValueError("Mismatched source and rotor in the tetrahedral matrix")
    step = base / "Tetra/Geometry" / (code + ".step")
    if not step.is_file() and code == "M150":
        step = base.parent / "CAD" / "NF34P-097.step"
    if not step.is_file():
        raise FileNotFoundError(step)
    cad_flow.launch(step, c, dest, prepare_only)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Enable assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matrix", type=Path)
    parser.add_argument(
        "kind",
        choices=["flow", "structure", "spin", "gas", "moving", "tetra", "moving_tetra"],
    )
    parser.add_argument("name")
    parser.add_argument("output", type=Path)
    parser.add_argument("--prepare-only", action="store_true")
    q = parser.parse_args()
    if re.fullmatch(r"[A-Za-z0-9_-]+", q.name) is None:
        parser.error("Invalid case identifier")
    table = json.loads(q.matrix.read_text())
    c = table[q.kind][q.name]
    if q.kind == "flow":
        build_flow(c, q.name, q.output, q.prepare_only)
    elif q.kind == "structure":
        build_structure(c, q.name, q.output, q.matrix.parent, q.prepare_only)
    elif q.kind == "spin":
        from spin import Wheel

        key = c["source"]
        if key not in table["structure"] or not re.fullmatch(r"[A-Za-z0-9_-]+", key):
            parser.error("Missing elastic field")
        spec = table["structure"][key]
        base = q.matrix.parent
        load = Path(spec["load"])
        if load.suffix != ".csv" or load.name != str(load):
            parser.error("Missing load CSV")
        src = base / "Structure/Fields" / (key + ".npz")
        if not src.is_file():
            src = q.output / key / (key + ".npz")
            if not src.is_file():
                build_structure(spec, key, q.output, base, q.prepare_only)
        if not q.prepare_only:
            out = q.output / (q.name + ".npz")
            if out.is_file() or out.with_suffix(".json").is_file():
                raise FileExistsError(out)
            loads = base / "Structure/Loads" / load
            rotor = Wheel(
                src,
                loads,
                E=c["modulus_GPa"] * 1e9,
                build_gap_mm=spec.get("build_gap_mm", 0.30),
            )
            results = rotor.solve(
                c["rpm"], c["interference_diametral_um"], c["air_scale"]
            )
            results[0].update(c)
            rotor.save(out, loads, *results)
            print(json.dumps(results[0], indent=2))
    elif q.kind == "tetra":
        build_tetra(table, c, q.matrix.parent, q.output / q.name, q.prepare_only)
    else:
        parent = "tetra" if q.kind == "moving_tetra" else "flow"
        if c["source"] not in table[parent] or not re.fullmatch(
            r"[A-Za-z0-9_-]+", c["source"]
        ):
            parser.error("Missing incompressible source")
        src = q.output / c["source"]
        if not src.is_dir():
            if q.prepare_only:
                parser.error(
                    "Need the source flow solution before preparing this continuation"
                )
            if parent == "tetra":
                build_tetra(table, table[parent][c["source"]], q.matrix.parent, src)
            else:
                build_flow(table[parent][c["source"]], c["source"], q.output)
        if parent == "tetra":
            spec = json.loads((src / "conditions.json").read_text())
            if not all(spec.get(k) == v for k, v in table[parent][c["source"]].items()):
                parser.error(
                    "The local tetrahedral solution differs from the case matrix"
                )
        dest = q.output / q.name
        if q.kind == "gas":
            import gas

            gas.prepare(
                src,
                dest,
                c["revs"],
                c["spr"],
                c.get("wall_K"),
                c.get("moving_grid", False),
            )
            if not q.prepare_only:
                run(dest, "rhoPimpleFoam", "log")
                print(json.dumps(gas.report(dest), indent=2))
        else:
            import sliding

            sliding.prepare(
                src,
                dest,
                c["revs"],
                c["spr"],
                c["mpi_ranks"],
                scheme=c.get("time_scheme", "Euler"),
            )
            if not q.prepare_only:
                run(dest, "checkMesh", "meshlog")
                solve(dest, "pimpleFoam", c["mpi_ranks"])
                print(json.dumps(sliding.report(dest), indent=2))
