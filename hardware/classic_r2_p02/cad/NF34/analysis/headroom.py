"""Bracket the first torque limit across matched motor and skirt scenarios.

A steady, ideal PWM controller can use any duty up to the RMS-limited
duty at each speed. A positive margin throughout an interval is sufficient
for traversal in this quasistatic model. Do not infer timing, safety,
temperature, or the ability of a fixed-duty driver to follow the envelope.
"""

import argparse
import csv
import gzip
from collections import defaultdict
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
from pathlib import Path

from contact_gap import data
from electrical import AREA, LIMIT, save
from mounted_sweep import select_mount
from paired_demand import FREQUENCIES, settings
from ranking import make_curve, moving_table, samples
from winding import Motor, cycle, under_limit


@dataclass(frozen=True)
class Bound:
    low: float
    high: float
    reason: str


def envelope(m, hz, limit=LIMIT):
    """Cache the drive, independent of rotor geometry and skirt leakage."""
    if hz <= 0 or limit <= 0:
        raise ValueError("Positive carrier and current required")

    @lru_cache(maxsize=16384)
    def duty(n):
        return under_limit(m, hz, n, limit).duty

    @lru_cache(maxsize=32768)
    def torque(n, d):
        return m.k * (cycle(m, n, hz, d).mean_A - m.drag_A)

    def bracket(curve, tol_rpm=0.1):
        """Lower edge has positive margin throughout. Upper edge cannot pass.

        At a fixed duty, increasing back EMF cannot raise the instantaneous
        periodic current. Thus the permitted duty grows with speed. Testing
        the left permitted duty at the right load AND EMF bounds the entire
        interval's margin from below, even for a nonmonotone torque reserve.
        The upper witness checks a duty just above the bisection bound.
        This is an interval test of the model in ordinary floating point.
        """
        if tol_rpm <= 0:
            raise ValueError("Check speed tolerance")
        end = curve.speeds[-1]

        def fail(n):
            d = min(1.0, duty(n) + 1.0e-10)
            return torque(n, d) < curve.torque(n) - 1.0e-11

        if fail(0.0):
            return Bound(0.0, 0.0, "stall")

        def first(a, b, tol):
            if torque(b, duty(a)) > curve.torque(b) + 1.0e-11:
                return None
            if b - a <= tol:
                return a, b
            mid = (a + b) / 2
            return first(a, mid, tol) or first(mid, b, tol)

        # Fixed blocks allow sharing evaluations between differently sized maps.
        step = 8192
        for start in range(0, int(end) + 1, step):
            stop = min(start + step, end)
            if stop <= start:
                break
            width = tol_rpm / 2
            for _ in range(13):
                gap = first(start, stop, width)
                if gap is None:
                    break
                a, b = gap
                for n in (b, min(end, a + tol_rpm)):
                    if fail(n):
                        return Bound(a, n, "voltage" if duty(n) == 1 else "rms")
                width /= 4
            else:
                raise ArithmeticError(f"Ambiguous torque margin near {a:g} rpm")
        return Bound(end, end, "map")

    return bracket


def screen(curve, bound, cap=None, floor=0.0):
    """No pressure extrapolation, including below the FE data if applicable."""
    a, b = bound.low, bound.high
    source = bound.reason
    if cap is not None:
        if cap < a:
            source = "cap"
        a, b = min(a, cap), min(b, cap)
    if a < max(curve.speeds[0], floor):
        return a, b, None, None, "below"
    return a, b, curve(a).pa, curve(b).pa, source


def ranking(rows):
    """Relative deficit against the largest lower bound in the sampled band."""
    eligible = [r["pa"] for r in rows if r["pa"] is not None]
    best = max(eligible, default=None)
    for r in rows:
        pa = r["pa"]
        r["best_pa"] = best
        r["shortfall_pct"] = None if pa is None else 100 * (1 - pa / best)
    return rows


def summary(rows):
    """Finite sets. Missing FE/map coverage cannot supply a common bound."""
    if not rows or len({r["case"] for r in rows}) != len(rows):
        raise ValueError("Need unique scenarios")
    ok = [r for r in rows if r["pa"] is not None]
    low = min(ok, key=lambda r: r["pa"], default={})
    high = max(ok, key=lambda r: r["pa"], default={})
    gap = max(ok, key=lambda r: r["shortfall_pct"], default={})
    complete = len(ok) == len(rows)
    return {
        "cases": len(rows),
        "in_band": len(ok),
        "map_edge": sum(r["reason"] == "map" for r in ok),
        "over_3000": sum(r["pa"] > 3000 for r in ok),
        "over_3500": sum(r["pa"] > 3500 for r in ok),
        "within_2pct": sum(r["shortfall_pct"] <= 2 for r in ok),
        "common_pa": low.get("pa") if complete else None,
        "min_pa_in_band": low.get("pa"),
        "min_case": low.get("case"),
        "max_pa_in_band": high.get("pa"),
        "max_case": high.get("case"),
        "worst_shortfall_pct": gap.get("shortfall_pct") if complete else None,
        "gap_case": gap.get("case") if complete else None,
        "max_width_Pa": max((r["upper_pa"] - r["pa"] for r in ok), default=None),
    }


def mode_caps(base, fine=None):
    """Match curves across meshes before applying the more restrictive speed."""
    if not base or any(v is None or v <= 0 for v in base.values()):
        raise ValueError("Missing positive structure limit")
    caps = {
        "electrical": dict.fromkeys(base),
        "fixed50k": dict.fromkeys(base, 50000),
        "br07_10": base,
    }
    if fine is not None:
        if base.keys() != fine.keys() or any(
            v is None or v <= 0 for v in fine.values()
        ):
            raise ValueError("Need paired limits for both grids")
        caps["br07_10_both"] = {k: min(v, fine[k]) for k, v in base.items()}
    return caps


def study(
    root, codes, *, out=None, limit=LIMIT, nominal=False, hz=FREQUENCIES, both=False
):
    if (
        not codes
        or len(set(codes)) != len(codes)
        or not all(k.isalnum() for k in codes)
    ):
        raise ValueError("Check rotor codes")
    folder = root / "Moving/Families"
    nodes = data(folder / "mounted_nodes.csv")
    table = moving_table(root)
    dest = out or folder
    dest.mkdir(parents=True, exist_ok=True)
    params = [(Motor(), AREA)] if nominal else list(settings())
    motors = defaultdict(list)
    for i, (m, area) in enumerate(params, start=1):
        motors[m].append((i, area))
    areas = sorted({a for _, a in params})
    curves = {}
    fixed = {}
    for code in codes:
        field = samples(table, code)
        for area in areas:
            curves[code, area] = make_curve(field, area)
        cap, why = select_mount(nodes, code, "br07").first_boundary(0.10, 10)
        if cap is None:
            raise ValueError(f"Structure screen unavailable for {code} ({why})")
        fixed[code] = cap
    fine = None
    if both:
        finer = data(folder / "mounted_fine_nodes.csv")
        fine = {
            c: select_mount(finer, c, "br07").first_boundary(0.10, 10)[0] for c in codes
        }
    caps = mode_caps(fixed, fine)
    results = []
    writer = None
    with gzip.open(
        dest / "headroom_cases.csv.gz", "wt", newline="", encoding="utf-8"
    ) as f:
        for freq in hz:
            stats = defaultdict(list)
            for m, cases in motors.items():
                solve = envelope(m, freq, limit)
                for i, area in cases:
                    found = {c: solve(curves[c, area]) for c in codes}
                    for mode, limits in caps.items():
                        rows = []
                        for code in codes:
                            cap = limits[code]
                            a, b, low, high, reason = screen(
                                curves[code, area],
                                found[code],
                                cap,
                                32000 if mode.startswith("br07") else 0,
                            )
                            rows.append(
                                {
                                    "case": i,
                                    "geometry": code,
                                    "screen": mode,
                                    "hz": freq,
                                    "limit_A": limit,
                                    "k": m.k,
                                    "R_ohm": m.resistance,
                                    "drag_A": m.drag_A,
                                    "V": m.bus_V,
                                    "brush_V": m.brush_V,
                                    "L_uH": m.inductance_uH,
                                    "CdA_mm2": area,
                                    "rpm": a,
                                    "upper_rpm": b,
                                    "pa": low,
                                    "upper_pa": high,
                                    "reason": reason,
                                }
                            )
                        for r in ranking(rows):
                            if writer is None:
                                writer = csv.DictWriter(f, fieldnames=list(r))
                                writer.writeheader()
                            writer.writerow(r)
                            stats[mode, r["geometry"]].append(r)
            for mode, code in product(caps, codes):
                group = stats[mode, code]
                assert len(group) == len(params)
                results.append(
                    {
                        "hz": freq,
                        "screen": mode,
                        "geometry": code,
                        "limit_A": limit,
                        **summary(group),
                    }
                )
            print(freq, len(params), len(codes), flush=True)
    save(dest / "headroom.csv", results)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("codes", nargs="+")
    p.add_argument("--out", type=Path)
    p.add_argument(
        "--both", action="store_true", help="Also enforce the 75 µm structure grid"
    )
    p.add_argument("--nominal", action="store_true")
    p.add_argument("--limit", type=float, default=LIMIT)
    p.add_argument("--hz", type=float, nargs="+", default=FREQUENCIES)
    study(**vars(p.parse_args()))
