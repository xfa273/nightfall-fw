"""Estimate electrical headroom if thrust adds shaft friction, offline only.

The equivalent length is the coefficient of incremental torque per axial
load. It is not a shaft dimension or a measured bearing property. Baseline
no-load current remains in the motor equation. A zero coefficient must
recover the nominal fan curve, including the acceleration barrier.
"""

import argparse
from dataclasses import replace
from math import pi
from pathlib import Path

from electrical import AREA, HZ, LIMIT, REFERENCE_PA, save
from operating import Curve, best, steady
from winding import Motor, under_limit

FREQ = (HZ[0], 20000, 50000, 100000, 200000)
EFFECTIVE_MM = (0.0, 0.025, 0.05, 0.10)


class WithBearing:
    """Torque has units mN m. An effective length in mm times N has these units."""

    def __init__(self, curve, length_mm):
        if length_mm < 0:
            raise ValueError("Nonnegative additional resistance only")
        self.base = curve
        self.coefficient = length_mm
        self.speeds = curve.speeds
        self.area = curve.area

    def __call__(self, n):
        a = self.base(n)
        return replace(a, torque=a.torque + a.thrust * self.coefficient)

    def torque(self, n):
        return self(n).torque


def margin(curve, m, hz, rpm, limit=LIMIT):
    """Largest local torque under RMS and voltage bounds, net of drag and fan."""
    pt = curve(rpm)
    drive = under_limit(m, hz, rpm, limit)
    extra = m.k * (drive.mean_A - m.drag_A) - pt.torque
    return {
        "rpm": rpm,
        "pressure_Pa": pt.pa,
        "thrust_N": pt.thrust,
        "aero_mNm": pt.torque,
        "I0_A": m.drag_A,
        "available_mean_A": drive.mean_A,
        "limit_A": limit,
        "headroom_mNm": extra,
        "local_length_mm": extra / pt.thrust,
    }


def on_path(curve, motor, hz, speed, limit=LIMIT, samples=600):
    """Search the extra-drag ceiling encountered before a desired speed.

    For each speed, divide the *excess* torque under the ideal electrical
    limit by the downward air load at that same speed. Find the smallest
    ratio. This includes acceleration, in contrast to the local ceiling.
    """
    if samples < 2 or not 0 < speed <= curve.speeds[-1]:
        raise ValueError("Requested speed or resolution outside range")
    grid = {speed * (j + 1) / samples for j in range(samples)}
    grid.update(n for n in curve.speeds if n <= speed)
    lowest = (float("inf"), None)
    for n in sorted(grid):
        a = margin(curve, motor, hz, n, limit)
        lowest = min(lowest, (a["local_length_mm"], n))
    return {"path_length_mm": lowest[0], "at_rpm": lowest[1], "samples": len(grid)}


def report(curve, motor, hz):
    caps = []
    checks = []
    for coeff in EFFECTIVE_MM:
        coupled = WithBearing(curve, coeff)
        x = best(coupled, motor, hz, LIMIT, bins=800)
        for key, n in [
            ("reference", curve.speed_at(REFERENCE_PA)),
            ("3kPa", curve.speed_at(3000)),
            ("50k", 50000),
            ("54k", 54000),
            ("drive", x["rpm"]),
        ]:
            b = curve(n)
            p = steady(coupled, motor, hz, n)
            if p is None:
                raise ValueError("No voltage available at this test condition")
            loss = b.thrust * coeff
            caps.append(
                {
                    "hz": hz,
                    "CdA_mm2": curve.area,
                    "criterion": key,
                    "extra_mm": coeff,
                    "limit_rms_A": LIMIT,
                    "first_limit": x["active"],
                    "within_drive": int(n <= x["rpm"] + 1e-5),
                    "rpm": n,
                    "pa": b.pa,
                    "thrust_N": b.thrust,
                    "aero_mNm": b.torque,
                    "bearing_mNm": loss,
                    "bearing_W": loss * n * pi / 30000,
                    "additional_mean_A": loss / motor.k,
                    **{
                        k: p[k]
                        for k in ("duty", "mean_A", "rms_A", "copper_W", "bus_W")
                    },
                }
            )
            if coeff == 0 and key != "drive":
                checks.append(
                    {
                        "hz": hz,
                        "CdA_mm2": curve.area,
                        "criterion": key,
                        **margin(curve, motor, hz, n),
                        **on_path(curve, motor, hz, n),
                    }
                )
    return caps, checks


def study(directory):
    curve = Curve.read(directory / "fan_map.csv", AREA)
    motor = Motor()
    grid, bounds = [], []
    for hz in FREQ:
        rows, caps = report(curve, motor, hz)
        grid.extend(rows)
        bounds.extend(caps)
    save(directory / "Electrical/axial_drag.csv", grid)
    save(directory / "Electrical/drag_margin.csv", bounds)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    study(**vars(parser.parse_args()))
