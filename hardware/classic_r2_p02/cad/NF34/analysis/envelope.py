"""Compare winding-limited points with *hypothetical* fit and stress screens.

No material, bearing, vibration, retention or continuous-current limit is
known. The pressure curve uses Cd*A = 0.9 mm^2. The independent structural
nodes use prescribed flow 4.27*n/54000 L/min and a clamped, unstrained bore.
Report the difference in predicted thrust instead of treating the two flow
conditions or the two models as identical. Do not extrapolate the structure.
"""

import argparse
from bisect import bisect_left
from itertools import pairwise, product
from math import isfinite, sqrt
from pathlib import Path

from contact_gap import data
from electrical import AREA, HZ, save
from operating import BelowFlowMap, Curve, best, steady
from winding import Motor

KEYS = ("stress_MPa", "floor_mm", "side_mm", "top_to_pad_mm", "down_N")
GAPS = KEYS[1:4]


class Support:
    """Piecewise linear response in squared speed, paired to a single mount."""

    def __init__(self, rows):
        rows = sorted(rows, key=lambda a: float(a["rpm"]))
        self.n = [float(a["rpm"]) for a in rows]
        self.val = [{k: float(a[k]) for k in KEYS} for a in rows]
        if (
            len(self.n) < 2
            or any(not isfinite(v) or v <= 0 for v in self.n)
            or any(b <= a for a, b in zip(self.n, self.n[1:]))
            or any(not isfinite(x) for row in self.val for x in row.values())
        ):
            raise ValueError("Check speed and support rows")

    def __call__(self, rpm):
        if not self.n[0] <= rpm <= self.n[-1]:
            raise ValueError("Speed outside support calculation")
        j = max(1, bisect_left(self.n, rpm))
        a, b = self.n[j - 1 : j + 1]
        f = (rpm**2 - a**2) / (b**2 - a**2)
        x, y = self.val[j - 1 : j + 1]
        return {k: x[k] * (1 - f) + y[k] * f for k in KEYS}

    def first_boundary(self, reserve, cap):
        """First crossing, including cases where the gap re-opens at high speed."""
        if (
            not isfinite(reserve)
            or reserve < 0
            or (cap is not None and (not isfinite(cap) or cap <= 0))
        ):
            raise ValueError("Check clearance and stress screens")
        stop = self.n[-1], "last_node"
        for k in (*GAPS, *(("stress_MPa",) if cap is not None else ())):
            margin = [
                cap - x[k] if k == "stress_MPa" else x[k] - reserve for x in self.val
            ]
            if margin[0] < 0:
                return None, k
            for i, (a, b) in enumerate(pairwise(margin)):
                if b < 0:
                    n0, n1 = self.n[i], self.n[i + 1]
                    rpm = sqrt(n0 * n0 + (n1 * n1 - n0 * n0) * a / (a - b))
                    if rpm < stop[0]:
                        stop = rpm, k
                    break
        return stop


def mounts(path):
    """Use fixed front, compression-only front and free front options."""
    rigid = data(path / "clearances.csv")
    unilateral = data(path / "contact_gap.csv")
    finest = min(float(r["mesh_mm"]) for r in unilateral)
    for tag, label in (("br07", "fixed"), ("br04", "free")):
        yield (
            label,
            Support(
                r
                for r in rigid
                if r["support"] == tag and float(r["build_gap_mm"]) == 0.3
            ),
        )
    for gap in (0.0, 0.05, 0.2):
        yield (
            f"contact_{gap:.2f}",
            Support(
                r
                for r in unilateral
                if float(r["mesh_mm"]) == finest
                and float(r["build_gap_mm"]) == 0.3
                and float(r["spacer_gap_mm"]) == gap
            ),
        )


def study(root):
    curve = Curve.read(root / "fan_map.csv", AREA)
    motor = Motor()
    supports = dict(mounts(root / "Structure"))
    checked = []
    for name, mount in supports.items():
        if not (
            mount.n[0] == 32000
            and mount.n[-1] == 73000
            and set(mount.n) <= set(curve.speeds)
        ):
            raise ValueError("Unexpected structural grid")
        for n in mount.n:
            f = mount(n)
            a = curve(n)
            checked.append(
                {
                    "mount": name,
                    "rpm": n,
                    "q_structure": n * 4.27 / 54000,
                    "q_system": a.q,
                    "thrust_system_N": a.thrust,
                    "delta_thrust_pct": 100 * (a.thrust / f["down_N"] - 1),
                    **f,
                }
            )
    save(root / "Structure" / "flow_match.csv", checked)
    rows = []
    for limit, hz in product((0.60, 0.80, 0.95, 0.99), HZ):
        try:
            drive = best(curve, motor, hz, limit, bins=400)
        except BelowFlowMap:
            # Preserve this combination with no extrapolated pressure or speed.
            drive = {"rpm": None, "pa": None, "active": "below_flow_map"}
        for label, reserve, cap in product(
            supports, (0.0, 0.10, 0.15, 0.20), (None, 8.0, 10.0, 12.0)
        ):
            mount = supports[label]
            mech, tag = mount.first_boundary(reserve, cap)
            params = {
                "limit_A": limit,
                "hz": hz,
                "mount": label,
                "clearance_screen_mm": reserve,
                "stress_screen_MPa": cap,
                "drive_rpm": drive["rpm"],
                "drive_Pa": drive["pa"],
                "drive_active": drive["active"],
                "structure_rpm": mech,
                "structure_active": tag,
            }
            values = dict.fromkeys(
                ("rpm", "pa", "rms_A", "copper_W", "duty", "q", "thrust", *KEYS)
            )
            if drive["rpm"] is None:
                active = "below_flow_map"
            elif mech is None:
                active = "below_first_node"
            elif drive["rpm"] < mount.n[0]:
                active = "below_mechanical_range"
            else:
                n = min(mech, drive["rpm"])
                active = tag if n == mech else drive["active"]
                u = {**steady(curve, motor, hz, n), **mount(n)}
                values = {k: u[k] for k in values}
                if (
                    u["rms_A"] > limit + 1e-6
                    or min(u[k] for k in GAPS) < reserve - 1e-7
                    or (cap is not None and u["stress_MPa"] > cap + 1e-6)
                ):
                    raise ArithmeticError("Unmet screen")
            rows.append({**params, "active": active, **values})
    save(root / "Electrical" / "coupled_screens.csv", rows)
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("analysis", type=Path)
    study(parser.parse_args().analysis)
