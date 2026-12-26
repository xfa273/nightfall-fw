"""Offline assembly viewer for the 0.97 mm bore prototypes. Uses the verified, unscaled CAD geometry."""

import argparse
import csv
import json
import math
import tempfile
from pathlib import Path

import cadquery as cq

from mounted import read
from production import BORE, MODELS, verified_model
from rotor import build
from viewer import object_data


def models(package):
    name, _, d = verified_model(package)
    fixed, fan = read(package / "CAD" / (name + "-Mounted.step"))
    ref = json.loads((package / "Checks/print.json").read_text())
    assert ref["nominal_bore_mm"] == BORE and ref["part"] == name + "-097"
    part = build(d, BORE).translate((0, 0, d.gap))
    assert abs(part.Volume() / fan.Volume() - 1) < 1.0e-5
    shim = cq.importers.importStep(
        str(package / "Fixture/NF34-SetupFork-t040.step")
    ).val()
    with tempfile.TemporaryDirectory() as tmp:
        parts = {k: object_data(v, Path(tmp)) for k, v in fixed.items()}
        parts[name] = object_data(part, Path(tmp), True)
        parts["Jig-" + name + "-Gauge"] = object_data(shim, Path(tmp))
    parts[name]["spec"] = {
        "n": d.n,
        "angle": d.lean,
        "vane": round(d.roof - d.gap, 2),
        "root": d.leading,
        "thickness": d.blade,
        "tip": round(d.radius - d.inset, 2),
        "jig": 0.4,
        "mass": ref["mass_g"],
        "leader": round(249 - 19 * (d.roof + d.disc / 2)),
    }
    return parts


def cases(path, ids, name):
    code, design = MODELS[name]
    with path.open(encoding="utf-8-sig") as fp:
        data = {r["case"]: r for r in csv.DictReader(fp)}
    rows = []
    for key in ids:
        row = data[key]
        assert (
            code in key
            or code == "M150"
            and key in {"ALE54B", "Move54B", "Move54", "Whole54"}
        )
        assert int(row["vanes"]) == design.n
        assert float(row["lean_deg"]) == design.lean
        assert float(row["rpm"]) == 54000
        assert abs(float(row["blade_height_mm"]) - (design.roof - design.gap)) < 1.0e-6
        rows.append(
            {
                k: float(row[k])
                for k in ("rpm", "flow_L_min", "suction_Pa", "shaft_mW", "mount_arms")
            }
        )
    assert [r["mount_arms"] for r in rows] == [0, 0, 0, 1]
    return {name: rows}


def write(dest, parts, rows, moving=False):
    (name,) = rows
    _, design = MODELS[name]
    template = Path(__file__).with_name("viewer.html").read_text()

    def sub(old, new):
        nonlocal template
        assert old in template
        template = template.replace(old, new)

    def between(a, b, s):
        nonlocal template
        i = template.index(a)
        template = template[:i] + s + template[template.index(b, i) :]

    between("<h2>羽根車の比較", "<dl>", "<h2>NF34P　試作寸法</h2>\n      ")
    between(
        "回転数は計算条件です。",
        "</p>",
        "回転数は解析条件です。許容回転数は未確認です。φ0.97の造形穴とφ1の軸は図面上で直径0.03重なります。実際の穴径と割れを確認し、無理に押し込まないでください。\n      ",
    )
    between(
        "主板に載せる前に、",
        '";',
        "マウント下面とボス上面の間に実測0.40のシムを入れて位置を確認します。シムに圧入力をかけず、組み付け後に必ず抜きます。",
    )
    sub(
        "上段は 1 流路、",
        ("移動格子。" if moving else "回転座標系 MRF。") + "上段は 1 流路、",
    )
    sub("接着治具", "位置決め")
    sub("仕上げ穴 φ1.03", "軸穴 φ0.97")
    sub("平行出し治具", "位置決めシム")
    sub("円板 0.68", f"円板 {design.disc:.2f}")
    sub("M590 ", "M669 ")
    sub("L622 162H655", "L644 173H672")
    sub("NF34-Flow.html", "NF34P-Motor.html")
    sub("圧力と流速を調べる", "巻線電流と負圧を計算")
    sub("NF34-Design.pdf", "NF34P-Design.pdf")
    sub('      NF34U: "#12868c",\n      NF34S: "#12868c",\n', "")
    sub("NF34E", name)
    sub(
        '<a href="NF34P-Design.pdf"',
        '<a href="NF34P-Flow.html" style="color: #00666e">圧力と流速</a> <a href="NF34P-Design.pdf"',
    )
    # Align the procedural highlight with the actual vane pitch and sweep.
    pitch = 2 * math.pi / design.n
    angle = math.radians(design.lean)
    sub("vaneHeight<1.5?3.4:5.95", f"{design.leading + design.blade / 2:.8f}")
    sub(".46630766*log", f"{math.tan(angle):.9f}*log")
    sub(
        "mod(a+.26179939,.52359878)-.26179939",
        f"mod(a+{pitch / 2:.9f},{pitch:.9f})-{pitch / 2:.9f}",
    )
    sub("r*.90630779", f"r*{math.cos(angle):.9f}")
    sub("nearBlade-.35", f"nearBlade-{design.blade / 2:.8f}")
    sub(
        "15.92,16.53",
        f"{design.radius - design.inset - design.blade / 2:.4f},{design.radius - design.inset:.4f}",
    )
    sub('jig ? (key.endsWith("R") ? 21 : -21) * apart : 0,', "0,")
    sub(
        "single ? 0 : fixture ? -4 : 12,",
        "single ? 0 : fixture ? (4 + 9 * apart - (jig ? 15 * apart : 0)) : 12,",
    )
    sub(
        "Math.max(54, Math.min(1, (h / w) * 1.05) * (58 + 44 * apart))",
        "72 + 10 * apart",
    )
    sub("治具を引き抜く", "シムを引き抜く")
    sub("治具の厚さ ", "位置決めシム ")
    sub(
        "上段は 1 流路、最下段はたわみと Y 字マウントを含む全周計算。",
        "上段は周期境界で1流路を解析。最下段はY字マウントを含む全周計算。どちらも変形を反映しています。",
    )
    sub(
        "<dt>羽根</dt>",
        "<dt>軸穴 / 軸の掛かり</dt><dd>φ0.97 / 2.60</dd>\n        <dt>羽根</dt>",
    )
    sub(
        'r.mount_arms ? r.flow_L_min + " 全周" : r.flow_L_min',
        'fixed(r.flow_L_min, 2) + (r.mount_arms ? " 全周" : "")',
    )
    if design.rim_corner:
        sub("内端 / 外端の半径", "内端 / リング内半径")
        sub(
            "<dt>質量の目安</dt>",
            f"<dt>外周リングの厚さ</dt><dd>{design.inset:.2f}</dd>\n        <dt>質量の目安</dt>",
        )
        sub(
            "回転数は解析条件です。",
            "外周リングとポケット底面の隙間から排気します。回転数は解析条件です。",
        )
        sub(
            "float endCap=",
            f"occlusion=max(occlusion,smoothstep({design.radius - design.inset - 0.95:.4f},{design.radius - design.inset:.4f},r));\n  float endCap=",
        )
    template = template.replace("NF34P", name)
    if name == "NF34W011":
        sub("NF34W011-Motor.html", "NF34C-Motor.html#W011")
        sub("NF34W011-Design.pdf", "Alternatives/W011/NF34W011-Drawing.pdf")
        sub(
            "設計・組付図</a>",
            '製作・組付図</a> <a href="NF34-Selection.pdf" style="color: #00666e">巻線電流と形状の比較</a>',
        )
    elif name == "NF34P":
        sub("NF34P-Design.pdf", "NF34P-Drawing.pdf")
    for k, v in [("__CAD__", parts), ("__CFD__", rows)]:
        sub(k, json.dumps(v, separators=(",", ":"), allow_nan=False))
    dest.write_text(template)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("package", type=Path)
    ap.add_argument("names", nargs=4)
    ap.add_argument("--moving", action="store_true")
    ap.add_argument(
        "--results", type=Path, help="Shared results directory for Alternatives/W011"
    )
    q = ap.parse_args()
    name, key, _ = verified_model(q.package)
    results = q.results or q.package
    if name == "NF34W011":
        if q.package.resolve() != (results / "Alternatives" / key).resolve():
            ap.error("Use --results with the root containing Alternatives/W011")
    elif results != q.package:
        ap.error("Only the W011 alternative shares the NF34C results folder")
    folder = results / "Analysis"
    if q.moving:
        folder /= "Moving"
    write(
        results / (name + "-Review.html"),
        models(q.package),
        cases(folder / "transient.csv", q.names, name),
        q.moving,
    )
