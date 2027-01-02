"""Verify response integration against independent time-to-speed quadrature."""

import unittest
from dataclasses import replace
from itertools import product

from electrical import HZ, LIMIT
from operating import Air, Curve, best, ramp, steady
from response import available, schedule
from selection import SPEEDS
from winding import Motor


class Response(unittest.TestCase):
    def setUp(self):
        self.c = Curve(
            [
                Air(
                    1000 * n,
                    4.2 * n / 54,
                    3520 * (n / 54) ** 2,
                    0.61 * (n / 54) ** 1.8,
                    1.8 * (n / 54) ** 2,
                )
                for n in SPEEDS
            ],
            0.9,
        )
        self.j = 1.47e-7
        self.m = Motor()

    def test_before_hold(self):
        for hz in (HZ[0], 100000):
            target = 26000
            arrival = ramp(self.c, self.m, hz, LIMIT, self.j, target, steps=900)
            (first,) = schedule(
                self.c,
                self.m,
                hz,
                LIMIT,
                self.j,
                48000 if hz == 100000 else target + 100,
                times=[arrival["seconds"]],
            )
            self.assertAlmostEqual(first["rpm"], target, delta=2)
            self.assertAlmostEqual(first["bus_J"], arrival["bus_J"], delta=0.0001)
            self.assertAlmostEqual(first["copper_J"], arrival["copper_J"], delta=0.0001)
            self.assertGreater(first["unresolved_s"], 0)
            self.assertGreater(first["elapsed_s"], first["unresolved_s"])

    def test_speed_stop_energy(self):
        rpm, hz = 43000, 100000
        a = ramp(self.c, self.m, hz, LIMIT, self.j, rpm, steps=700)
        e = steady(self.c, self.m, hz, rpm)
        results = list(schedule(self.c, self.m, hz, LIMIT, self.j, rpm))
        for r in results:
            if r["elapsed_s"] >= a["seconds"] + 0.001:
                extra = r["elapsed_s"] - a["seconds"]
                self.assertEqual(r["rpm"], rpm)
                self.assertAlmostEqual(
                    r["copper_J"], a["copper_J"] + extra * e["copper_W"], delta=0.0001
                )
                self.assertAlmostEqual(
                    r["bus_J"], a["bus_J"] + extra * e["bus_W"], delta=0.0001
                )
            self.assertLessEqual(r["elapsed_rms_A"], LIMIT + 1.0e-8)
        self.assertIsNone(results[0]["instant_Pa"])
        self.assertEqual(results[0]["integrated_Pa_s"], 0)
        self.assertAlmostEqual(
            results[-1]["integrated_Pa_s"] - results[-2]["integrated_Pa_s"],
            self.c(rpm).pa,
            delta=0.01,
        )

    def test_uncontrolled_ceiling_and_step(self):
        for voltage, hz in ((10.5, 100000), (12.6, HZ[0]), (11.1, 50000.0)):
            motor = replace(self.m, bus_V=voltage)
            pt = best(self.c, motor, hz, LIMIT)
            args = self.c, motor, hz, LIMIT, self.j, pt["rpm"]
            series = list(schedule(*args))
            refined = list(schedule(*args, step=0.00125))
            for a, b in zip(series, refined, strict=True):
                self.assertLessEqual(a["rpm"], pt["rpm"])
                self.assertAlmostEqual(a["rpm"], b["rpm"], delta=2)
                self.assertAlmostEqual(
                    a["integrated_Pa_s"], b["integrated_Pa_s"], delta=0.25
                )
                self.assertAlmostEqual(a["copper_J"], b["copper_J"], delta=0.001)

    def test_reject_unreachable_target(self):
        with self.assertRaises(ValueError):
            list(schedule(self.c, self.m, HZ[0], 0.52, self.j, 72000))

    def test_additional_knots(self):
        keys = [f"NU147{q}{n}" for n, q in product(SPEEDS + (80, 85), "ZRH")]
        self.assertEqual(available(keys, "U147"), SPEEDS + (80, 85))
        with self.assertRaises(ValueError):
            available(keys[:-1], "U147")
        with self.assertRaises(ValueError):
            available(keys, "U157")
