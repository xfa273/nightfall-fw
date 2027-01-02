"""Convert an NF34 CFD map into a system curve and winding-limited operating point.

Pressures denote positive suction magnitudes. Areas are Cd*A in mm². All
extrapolation above the largest solved speed is excluded from the results.
"""

import argparse
import csv
import json
from bisect import bisect_right
from dataclasses import asdict, dataclass
from math import exp, log, pi, sqrt
from pathlib import Path

from winding import Motor, at_speed, cycle, reachable, under_limit

DENSITY = 1.20
GRAVITY = 9.80665


def flow(area, pressure):
    return 0.06 * area * sqrt(2 * pressure / DENSITY)


def force_gf(pressure, footprint_cm2=30.0):
    return pressure * footprint_cm2 * 0.1 / GRAVITY


@dataclass(frozen=True)
class Air:
    rpm: float
    q: float
    pa: float
    torque: float
    thrust: float

    @classmethod
    def from_csv(cls, r):
        return cls(
            float(r["rpm"]),
            float(r["flow_L_min"]),
            float(r["suction_Pa"]),
            float(r["torque_mNm"]),
            -float(r["axial_N"]),
        )


def system_point(family, area):
    """Find the intersection on a fixed-speed piecewise linear pressure curve."""
    if area < 0 or len(family) < 2:
        raise ValueError("Check leakage and flow family")

    def residual(v):
        return v.q - flow(area, v.pa)

    a = family[0]
    if a.q != 0 or residual(family[-1]) < -1e-9:
        raise ValueError(f"Area outside computed range at {a.rpm:g} rpm")
    if not area:
        return a
    for b in family[1:]:
        if not (b.rpm == a.rpm and b.q > a.q and b.q / sqrt(b.pa) > a.q / sqrt(a.pa)):
            raise ValueError("Non-monotone leakage or different speed")
        if residual(b) >= -1e-9:
            lo, hi = 0.0, 1.0
            for _ in range(40):
                u = (hi + lo) / 2
                q = a.q + u * (b.q - a.q)
                pa = a.pa + u * (b.pa - a.pa)
                if q < flow(area, pa):
                    lo = u
                else:
                    hi = u
            return Air(
                a.rpm,
                q,
                pa,
                a.torque + u * (b.torque - a.torque),
                a.thrust + u * (b.thrust - a.thrust),
            )
        a = b
    raise ValueError("Unbracketed flow")


class Curve:
    def __init__(self, points, area):
        self.area = area
        self.knots = sorted(points, key=lambda p: p.rpm)
        self.speeds = [p.rpm for p in self.knots]
        if len(points) < 2 or min(p.rpm for p in points) <= 0:
            raise ValueError("Insufficient speed samples")
        prev = Air(0, 0, 0, 0, 0)
        for v in self.knots:
            if not (
                v.rpm > prev.rpm
                and v.pa > prev.pa
                and v.torque > prev.torque
                and v.thrust > 0
            ):
                raise ValueError("Non-positive or non-monotone air curve")
            prev = v

    @classmethod
    def read(cls, path, area):
        groups = {}
        with path.open(encoding="utf-8-sig") as fp:
            for row in csv.DictReader(fp):
                p = Air.from_csv(row)
                groups.setdefault(p.rpm, []).append(p)
        return cls(
            [system_point(sorted(g, key=lambda p: p.q), area) for g in groups.values()],
            area,
        )

    def __call__(self, rpm):
        if not 0 <= rpm <= self.speeds[-1] + 1e-6:
            raise ValueError("Speed outside computed range")
        i = bisect_right(self.speeds, rpm)
        if not i:
            # Startup only: approximate the unresolved low-speed band.
            a = self.knots[0]
            s = rpm / a.rpm
            return Air(
                rpm,
                flow(self.area, a.pa * s**2),
                a.pa * s**2,
                a.torque * s**1.8,
                a.thrust * s**2,
            )
        if i == len(self.speeds):
            return self.knots[-1]
        a, b = self.knots[i - 1 : i + 1]
        u = log(rpm / a.rpm) / log(b.rpm / a.rpm)

        def interp(x, y):
            return x * exp(u * log(y / x))

        pa = interp(a.pa, b.pa)
        return Air(
            rpm,
            flow(self.area, pa),
            pa,
            interp(a.torque, b.torque),
            interp(a.thrust, b.thrust),
        )

    def torque(self, rpm):
        return self(rpm).torque

    def speed_at(self, pa):
        if not self.knots[0].pa <= pa <= self.knots[-1].pa:
            raise ValueError("Specified suction outside calculated range")
        low, high = self.speeds[0], self.speeds[-1]
        for _ in range(48):
            mid = (low + high) / 2
            if self(mid).pa < pa:
                low = mid
            else:
                high = mid
        return low


def steady(curve, m, hz, rpm):
    air = curve(rpm)
    p = at_speed(m, hz, rpm, air.torque)
    if p is None:
        return None
    assert abs(p.power_balance(m, rpm)) < 1e-8
    assert abs(p.report(m, rpm)["shaft_W"] - air.torque * rpm * pi / 30000) < 1e-7
    blocked = cycle(m, 0, hz, p.duty)
    return {
        "hz": hz,
        "effective_mm2": curve.area,
        **asdict(air),
        "gf_at_30_cm2": force_gf(air.pa),
        **p.report(m, rpm),
        "direct_start_rms_A": blocked.rms_A,
        "direct_start_peak_A": blocked.peak_A,
    }


class BelowFlowMap(ValueError):
    """The reachable drive range does not intersect the pressure data."""


def best(curve, m, hz, limit_A, cap=None, bins=100):
    ceiling = curve.speeds[-1] if cap is None else min(cap, curve.speeds[-1])
    rpm, p = reachable(m, hz, curve.torque, limit_A, ceiling, bins)
    if p is None or rpm < curve.speeds[0]:
        raise BelowFlowMap("No reachable point in validated band")
    if rpm >= ceiling - 1e-5:
        reason = "map" if ceiling == curve.speeds[-1] else "rpm"
    elif p.duty > 1 - 1e-6:
        reason = "voltage"
    else:
        reason = "rms"
    out = steady(curve, m, hz, rpm)
    assert out["rms_A"] <= limit_A + 1e-7
    return {"limit_A": limit_A, "cap_rpm": ceiling, "active": reason, **out}


def ramp(curve, m, hz, limit_A, inertia_kgm2, target, steps=180):
    """Optimistic time/heat with perfect RMS control in each carrier period."""
    if not (inertia_kgm2 > 0 and 0 < target <= curve.speeds[-1] and steps > 1):
        raise ValueError("Check inertia, target and steps")
    elapsed = heat = energy = 0.0
    for j in range(steps):
        speed = (j + 0.5) * target / steps
        drive = under_limit(m, hz, speed, limit_A)
        net = m.k * (drive.mean_A - m.drag_A) - curve.torque(speed)
        if net <= 0:
            raise ValueError("Insufficient torque on acceleration")
        dt = inertia_kgm2 * (target * pi / 30 / steps) / (net * 0.001)
        elapsed += dt
        heat += drive.copper_W * dt
        energy += m.bus_V * drive.source_A * dt
    return {
        "target_rpm": target,
        "seconds": elapsed,
        "copper_J": heat,
        "bus_J": energy,
        "kinetic_J": 0.5 * inertia_kgm2 * (target * pi / 30) ** 2,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--area", type=float, default=0.9)
    parser.add_argument("--rms", type=float, default=0.95)
    parser.add_argument("--hz", type=float, default=50000.0)
    parser.add_argument("--cap", type=float)
    for k, v in asdict(Motor()).items():
        parser.add_argument("--" + k.replace("_", "-"), dest=k, type=float, default=v)
    q = vars(parser.parse_args())
    motor = Motor(**{k: q[k] for k in asdict(Motor())})
    curve = Curve.read(q["map"], q["area"])
    print(json.dumps(best(curve, motor, q["hz"], q["rms"], q["cap"]), indent=2))
