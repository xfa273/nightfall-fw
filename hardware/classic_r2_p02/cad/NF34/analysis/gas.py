"""Perfect-gas sensitivity started from a saved NF34 incompressible MRF case.

Only one passage, SST. Fixed ambient static pressure, fixed incoming volume
rate and adiabatic or fixed-temperature solid surfaces. No heat input from motor or bearings.
"""

import argparse
import json
import re
import shutil
from pathlib import Path

import numpy as np
from aeroload import values
from passage import header
from reproduce import run

P_AMBIENT = 101325.0
T_AMBIENT = 294.16
R_AIR = 8314.462618 / 28.965


def prepare(source, dest, revs=4, spr=1200, wall_K=None, moving=False):
    if wall_K is not None and not 250.0 <= wall_K <= 400.0:
        raise ValueError("Check wall temperature in kelvin")
    c = json.loads((source / "conditions.json").read_text())
    assert not c.get("annulus") and not c["laminar"]
    assert spr % 5 == 0 and revs >= 2
    last = max(
        (p for p in source.glob("0.*") if p.is_dir()), key=lambda p: float(p.name)
    )
    assert np.isclose(float(last.name), c["dt"] * c["unsteady"], rtol=1e-5)
    dest.mkdir(parents=True)
    for d in ("constant", "system"):
        shutil.copytree(source / d, dest / d)
    shutil.copy(source / "grid.npz", dest)
    t = dest / "0"
    t.mkdir()
    for name in ("U", "k", "nut", "omega"):
        s = (last / name).read_text().replace(f'"{last.name}"', '"0"')
        (t / name).write_text(s)
    s = (last / "p").read_text().replace(f'"{last.name}"', '"0"')
    s = s.replace("[0 2 -2 0 0 0 0]", "[1 -1 -2 0 0 0 0]")
    s = re.sub(r"value\s+uniform 0;", f"value uniform {P_AMBIENT};", s)
    a, b = s.split("\n(\n", 1)
    _, b = b.split("\n)\n", 1)
    p = values(last / "p") * 1.20 + P_AMBIENT
    with (t / "p").open("w") as fp:
        fp.write(a + "\n(\n")
        np.savetxt(fp, p, fmt="%.10g")
        fp.write(")\n" + b)
    for name, units, value, wall, core, entry, exit_bc in (
        (
            "T",
            "0 0 0 1",
            T_AMBIENT,
            "zeroGradient" if wall_K is None else f"fixedValue; value uniform {wall_K}",
            "zeroGradient",
            f"fixedValue; value uniform {T_AMBIENT}",
            f"inletOutlet; inletValue uniform {T_AMBIENT}; value uniform {T_AMBIENT}",
        ),
        (
            "alphat",
            "1 -1 -1 0",
            0,
            "compressible::alphatWallFunction; Prt 0.85; value uniform 0",
            *(["calculated; value uniform 0"] * 3),
        ),
    ):
        (t / name).write_text(
            header(name, "volScalarField")
            + f"""
dimensions [{units} 0 0 0];
internalField uniform {value};
boundaryField
{{
    rotor {{ type {wall}; }}
    stationary {{ type {wall}; }}
    core {{ type {core}; }}
    inlet {{ type {entry}; }}
    outlet {{ type {exit_bc}; }}
    sideA {{ type cyclic; }}
    sideB {{ type cyclic; }}
}}
"""
        )
    (dest / "constant/thermophysicalProperties").write_text(
        header("thermophysicalProperties")
        + """
thermoType
{
    type hePsiThermo;
    mixture pureMixture;
    transport const;
    thermo hConst;
    equationOfState perfectGas;
    specie specie;
    energy sensibleEnthalpy;
}
mixture
{
    specie { molWeight 28.965; }
    thermodynamics { Cp 1005; Hf 0; }
    transport { mu 1.812e-5; Pr 0.71; }
}
"""
    )
    sys = dest / "system"
    f = sys / "fvSchemes"
    f.write_text(
        f.read_text().replace(
            "div((nuEff*dev2(T(grad(U)))))",
            """div(phiMRF,p) Gauss limitedLinear 1;
    div(phi,h) Gauss limitedLinear 1;
    div(phi,K) Gauss linear;
    div(((rho*nuEff)*dev2(T(grad(U)))))""",
        )
    )
    f = sys / "fvSolution"
    f.write_text(
        f.read_text()
        .replace("U|k|omega", "U|h|k|omega")
        .replace(
            "    p\n",
            """    rho { solver diagonal; }
    rhoFinal { solver diagonal; }
    p
""",
        )
    )
    if moving:
        from sliding import motion, moving_wall

        assert not c.get("mount") and c.get("split")
        motion(dest, c["rpm"])
        u = t / "U"
        u.write_text(moving_wall(u.read_text()))
        f.write_text(
            f.read_text().replace(
                "PIMPLE\n{",
                "PIMPLE\n{\n    correctPhi no;\n    checkMeshCourantNo true;",
            )
        )
        g = sys / "fvSchemes"
        g.write_text(
            g.read_text().replace(
                "div(phiMRF,p) Gauss limitedLinear 1;",
                "div(phiMRF,p) Gauss limitedLinear 1;\n    div(meshPhi,p) Gauss linear;\n    div(phiv,p) Gauss linear;",
            )
        )
        c["gas_moving"] = True
    dt = 60 / c["rpm"] / spr
    steps = spr * revs
    f = sys / "controlDict"
    s = (
        f.read_text()
        .replace("pimpleFoam", "rhoPimpleFoam")
        .replace(
            "rho rhoInf;\n        rhoInf 1.20;", f"rho rho;\n        pRef {P_AMBIENT};"
        )
    )
    s = re.sub(r"deltaT [^;]+;", f"deltaT {dt:.12g};", s)
    s = re.sub(r"endTime [^;]+;", f"endTime {steps * dt:.12g};", s)
    s = s.replace(f"writeInterval {c['unsteady']};", f"writeInterval {steps};")
    for patch in ("inlet", "outlet"):
        s = (
            s.rstrip()[:-1]
            + f"""
    flux_{patch}
    {{
        type surfaceFieldValue;
        libs ("libfieldFunctionObjects.so");
        writeControl timeStep;
        writeInterval 5;
        regionType patch;
        name {patch};
        operation sum;
        writeFields false;
        fields (phi);
        log false;
    }}
}}
"""
        )
    f.write_text(s)
    c.update(
        case=dest.name,
        source=source.name,
        spr=spr,
        revs=revs,
        dt=dt,
        periods=revs,
        unsteady=steps,
        gas=True,
        wall_K=wall_K,
    )
    (dest / "conditions.json").write_text(json.dumps(c, indent=2))


def report(dest):
    c = json.loads((dest / "conditions.json").read_text())
    d = dest / "postProcessing"

    def series(name):
        return np.loadtxt(d / name / "0/surfaceFieldValue.dat")

    p = series("pressure")
    m = np.loadtxt(d / "torque/0/moment.dat")
    f = np.loadtxt(d / "torque/0/force.dat")
    inlet, outlet = series("flux_inlet"), series("flux_outlet")
    assert all(np.array_equal(b[:, 0], p[:, 0]) for b in (m, f, inlet, outlet))
    assert np.allclose(
        p[:, 0], np.arange(5, c["unsteady"] + 1, 5) * c["dt"], rtol=6e-6, atol=1e-10
    )
    last = max((p for p in dest.glob("0.*") if p.is_dir()), key=lambda p: float(p.name))
    assert np.isclose(float(last.name), c["dt"] * c["unsteady"], rtol=1e-5)
    temp = values(last / "T")
    vel = values(last / "U").reshape((-1, 3))
    speed = np.linalg.norm(vel, axis=1)
    ma = speed / np.sqrt(1.4 * R_AIR * temp)
    log = (dest / "log").read_text()
    assert log.rstrip().endswith("End") and np.all(temp > 0)
    n = c["n"]
    j = 2 * c["spr"] // 5
    pressure = P_AMBIENT - p[-j:, 1]
    torque = -1e3 * n * m[-j:, 3]

    def change(v):
        return v[j // 2 :].mean() - v[: j // 2].mean()

    ins = -n * inlet[-j:, 1].mean()
    outs = n * outlet[-j:, 1].mean()
    return {
        "case": dest.name,
        "source": c["source"],
        "moving_grid": bool(c.get("gas_moving")),
        "rpm": c["rpm"],
        "flow_L_min": c["q"],
        "suction_Pa": pressure.mean(),
        "torque_mNm": torque.mean(),
        "axial_N": n * f[-j:, 3].mean(),
        "last_rev_change_Pa": change(pressure),
        "last_rev_change_mNm": change(torque),
        "in_g_s": ins * 1e3,
        "out_g_s": outs * 1e3,
        "net_g_s": (outs - ins) * 1e3,
        "max_Mach": ma.max(),
        "min_K": temp.min(),
        "max_K": temp.max(),
        "max_Co": max(
            map(float, re.findall("Courant Number mean: [^ ]+ max: (.+)", log))
        ),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("dest", type=Path)
    parser.add_argument("--revs", type=int, default=4)
    parser.add_argument("--spr", type=int, default=1200)
    parser.add_argument("--wall-K", type=float)
    parser.add_argument("--moving", action="store_true")
    parser.add_argument("--prepare-only", action="store_true")
    a = parser.parse_args()
    prepare(a.source, a.dest, a.revs, a.spr, a.wall_K, a.moving)
    if not a.prepare_only:
        run(a.dest, "rhoPimpleFoam", "log")
        print(json.dumps(report(a.dest), indent=2))
