"""Screen PWM f*L values and bound winding RMS along an ideal speed ramp.

Continuous adjustment of duty at each speed; this is a quasistatic electrical
calculation only. The interval test separates available mean torque from
the transient current caused by raising the duty on a real board.
"""

import argparse
from dataclasses import dataclass, replace
from heapq import heappop, heappush
from itertools import pairwise
from math import sqrt
from pathlib import Path

from electrical import AREA, HZ, LIMIT, REFERENCE_PA, save
from operating import Curve, steady
from tolerance import edges
from winding import Motor, at_speed, cycle


@dataclass(frozen=True)
class Peak:
    rms_A: float
    upper_A: float
    witness_rpm: float
    points: int


def trace_bound(c, m, hz, rpm, tol_A=2e-4, decision=None):
    """Bound max RMS over [0,rpm] by monotonicity of duty and back EMF.

    Within each interval the endpoint requiring the most mean torque is
    also at the highest back EMF. Its balancing duty is the largest.
    At this or any smaller duty, the RMS is bounded by applying that same
    upper duty at the lowest back EMF of the interval. Refine the largest
    outstanding bound until resolved. Assumes a monotone torque map,
    constant motor losses, unidirectional drive and instantaneous tracking.
    If decision is given, stop as soon as the side of the limit is known.
    """
    if not (0 < rpm <= c.speeds[-1] + 1.0e-6 and 0 < tol_A < 1 and hz > 0):
        raise ValueError("Check speed, frequency or tolerance")
    seen = {}
    worst = -1.0
    speed = 0.0
    queue = []

    def point(n):
        nonlocal worst, speed
        p = at_speed(m, hz, n, c.torque(n))
        if p is None:
            raise ValueError("Insufficient voltage for the target speed")
        if p.rms_A > worst:
            speed, worst = n, p.rms_A
        seen[n] = p

    def push(a, b):
        # at_speed returns the lower duty of the last bisection pair.
        # Allow more than its 2^-38 final width plus arithmetic roundoff.
        d = min(1.0, seen[b].duty + 1e-10)
        upper = cycle(m, a, hz, d).rms_A
        if upper > worst:
            heappush(queue, (-upper, a, b))

    knots = [0.0, *(n for n in c.speeds if n < rpm), rpm]
    for x in knots:
        point(x)
    for a, b in pairwise(knots):
        push(a, b)
    while queue:
        high = max(-queue[0][0], worst)
        if high - worst <= tol_A or (
            decision is not None and (worst > decision or high <= decision)
        ):
            break
        _, a, b = heappop(queue)
        mid = (a + b) / 2
        if mid in seen or len(seen) > 30000:
            raise ArithmeticError("Interval sweep did not converge")
        point(mid)
        push(a, mid)
        push(mid, b)
    high = max(worst, -queue[0][0]) if queue else worst
    return Peak(worst, high, speed, len(seen))


def minimum_product(c, m, rpm, limit=LIMIT):
    """Bracket the RMS crossing in f [Hz] times L [H].

    The ideal RL solution in units of one period is invariant at fixed f*L.
    The two endpoints bracket a crossing, assuming monotone ripple reduction
    as f*L rises. The speed bound is independent of that assumption.
    """
    need = c.torque(rpm) / m.k + m.drag_A
    full = cycle(m, rpm, 1e5, 1.0)
    if need > full.mean_A:
        return "voltage", None, None
    if need >= limit:
        return "mean", None, None

    # A value sufficiently near zero is more useful than finely locating
    # a crossing below the practical switching envelope.
    low, high = 1.0e-5, 320.0

    def side(product):
        q = trace_bound(
            c, m, product * 1.0e6 / m.inductance_uH, rpm, tol_A=1.0e-6, decision=limit
        )
        if q.upper_A <= limit:
            return 1
        if q.rms_A > limit:
            return -1
        return 0

    if side(low) == 1:
        return "below_grid", 0.0, low
    if side(high) != 1:
        return "above_grid", high, None
    for _ in range(23):
        if high - low <= max(1.0e-5, high * 0.0005):
            break
        mid = sqrt(low * high)
        u = side(mid)
        if u > 0:
            high = mid
        elif u < 0:
            low = mid
        else:
            # The target touches a maximum to within the numerical tolerance.
            lo = mid * 0.9995
            hi = mid * 1.0005
            if side(lo) < 0 and side(hi) > 0:
                low = max(lo, low)
                high = min(hi, high)
            break
    if side(low) != -1 or side(high) != 1:
        raise ArithmeticError("Unresolved fL interval")
    return "crossing", low, high


def boundary_row(c, m, pa, limit):
    speed = c.speed_at(pa)
    status, lo, hi = minimum_product(c, m, speed, limit)
    return {
        "target_Pa": pa,
        "rpm": speed,
        "V": m.bus_V,
        "limit_A": limit,
        "mean_A": m.drag_A + c.torque(speed) / m.k,
        "status": status,
        "below_fL_ohm": lo,
        "pass_fL_ohm": hi,
        **{
            f"L_uH_at_{round(f)}Hz": 1.0e6 * hi / f if hi else None
            for f in (HZ[0], 20000, 50000, 100000, 200000)
        },
    }


def same_goal(c, m, pa, limit=LIMIT):
    rpm = c.speed_at(pa)
    if at_speed(m, 1e5, rpm, c.torque(rpm)) is None:
        return
    for hz in HZ:
        st = steady(c, m, hz, rpm)
        p = trace_bound(c, m, hz, rpm)
        assert p.upper_A + 1.0e-9 >= st["rms_A"] and p.rms_A + 1.0e-9 >= st["rms_A"]
        switch = edges(
            {**st, "L_uH": m.inductance_uH, "V": m.bus_V, "diode_V": m.diode_V}, 0.3
        )
        yield {
            "target_Pa": pa,
            "rpm": rpm,
            "V": m.bus_V,
            "L_uH": m.inductance_uH,
            "hz": hz,
            "fL_ohm": 1e-6 * hz * m.inductance_uH,
            "steady_A": st["rms_A"],
            "peak_on_path_A": p.rms_A,
            "upper_on_path_A": p.upper_A,
            "at_rpm": p.witness_rpm,
            "n_eval": p.points,
            "steady_duty": st["duty"],
            "status": "over"
            if p.rms_A > limit
            else "under"
            if p.upper_A <= limit
            else "near",
            "mean_A": st["mean_A"],
            "steady_copper_W": st["copper_W"],
            "DC_copper_W": m.resistance * st["mean_A"] ** 2,
            "extra_copper_W": st["copper_W"] - m.resistance * st["mean_A"] ** 2,
            "extra_winding_pct": 100 * ((st["rms_A"] / st["mean_A"]) ** 2 - 1),
            "bus_W": st["bus_W"],
            "edge_300ns_W": switch["estimated_edge_W"],
        }


def run(folder, extended=False):
    c = Curve.read(folder / "fan_map.csv", AREA)
    rows, threshold = [], []
    for v in (11.1, 10.5, 12.6):
        for pa in (REFERENCE_PA, 2000.0, 3000.0, 4000.0, 5000.0, 5500.0):
            m = replace(Motor(), bus_V=v)
            print(v, pa, flush=True)
            for limit in (LIMIT, 0.8, 0.7):
                threshold.append(boundary_row(c, m, pa, limit))
            for L in (5.0, 10.0, 20.0, 50.0) if extended else (20.0,):
                rows.extend(same_goal(c, replace(m, inductance_uH=L), pa))
    save(folder / "Electrical/fL_bounds.csv", threshold)
    save(folder / "Electrical/ripple_penalty.csv", rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--extended", action="store_true")
    run(**vars(ap.parse_args()))
