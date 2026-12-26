"""Start a PISO continuation of a steady MRF result in a fresh directory."""

import json
import re
import shutil
import sys
from pathlib import Path


def prepare(source, dest, dt=8e-6, steps=1600):
    c = json.loads((source / "conditions.json").read_text())
    dest.mkdir()
    for s in ["constant", "system"]:
        shutil.copytree(source / s, dest / s)
    (dest / "0").mkdir()
    for item in (source / str(c["steps"])).iterdir():
        if item.is_file():
            shutil.copy(item, dest / "0" / item.name)
    shutil.copy(source / "grid.npz", dest / "grid.npz")
    c.update(dt=dt, periods=steps * dt * c["rpm"] / 60, unsteady=steps)
    (dest / "conditions.json").write_text(json.dumps(c, indent=2))
    control = dest / "system/controlDict"
    a = (
        control.read_text()
        .replace("simpleFoam", "pimpleFoam")
        .replace("deltaT 1;", f"deltaT {dt:.11g};")
    )
    a = a.replace(f"endTime {c['steps']};", f"endTime {dt * steps:.11g};")
    a = a.replace(f"writeInterval {c['steps']};", f"writeInterval {steps};")
    control.write_text(a.replace("writeInterval 10;", "writeInterval 5;"))
    f = dest / "system/fvSchemes"
    a = f.read_text().replace("steadyState", "Euler").replace("bounded Gauss", "Gauss")
    f.write_text(re.sub(r"div\(phi,U\) .*?;", "div(phi,U) Gauss limitedLinearV 1;", a))
    f = dest / "system/fvSolution"
    a = f.read_text().split("SIMPLE")[0].strip()[:-1]
    f.write_text(
        a
        + """
    pFinal { $p; relTol 0.001; tolerance 1e-8; }
    "(U|k|omega)Final" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0.05; nSweeps 2; }
}
PIMPLE
{
    nOuterCorrectors 1;
    nCorrectors 2;
    nNonOrthogonalCorrectors 0;
    momentumPredictor yes;
}
"""
    )


if __name__ == "__main__":
    prepare(Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]))
