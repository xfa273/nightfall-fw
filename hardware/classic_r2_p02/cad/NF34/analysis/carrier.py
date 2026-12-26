"""Offline startup with fan inertia and the timing used by the F413 path runner.

No firmware, device interface or hardware commands. Integrate winding current
on both switch states, using the actual terminal current from the preceding
period. Rotor torque and back EMF are evaluated at a predicted mid-speed.
The aerodynamic map is quasi-steady and does not include the air spin-up,
choice of commutator angle, motor rotor inertia or stall friction variation.
"""

import argparse
import json
from collections import deque
from dataclasses import dataclass, replace
from math import ceil, exp, expm1, log1p, pi, sqrt
from pathlib import Path

import numpy as np
from electrical import (
    AREA,
    HZ,
    LIMIT,
    PRESCALER_ARR,
    REFERENCE_PA,
    fixed_pwm,
    save,
)
from operating import Curve, steady
from scipy.integrate import quad_vec
from winding import Motor, _moments, cycle

CARRIERS = (HZ[0], 20000.0, 50000.0, 100000.0, 200000.0)


def pwm_duty(hz, command):
    """Match integer division for CCR in f413_hw.c with an exact clock setting."""
    if not isinstance(command, int) or not 0 <= command <= 1000:
        raise ValueError("Command range 0 to 1000 per mille")
    arr = PRESCALER_ARR[HZ.index(hz)][1]
    return (command * (arr + 1) // 1000) / (arr + 1)


def ramp_update(target, full_ms=1200, update_ms=10):
    """Command changes assuming exact wait increments, no guard interruption."""
    if not 0 < target <= 1000 or full_ms < 1 or update_ms < 1:
        raise ValueError("Check ramp target or times")
    ms = (target * full_ms + 999) // 1000
    yield 0, 1
    for tick in range(update_ms, ms + update_ms, update_ms):
        elapsed = min(ms, tick)
        yield tick, (target * elapsed + ms - 1) // ms


@dataclass(frozen=True)
class Pulse:
    end_A: float
    integral_As: float
    square_A2s: float
    peak_A: float
    source_As: float
    dissipation_J: float


def pulse(m, rpm, period, duty, start):
    """One carrier period with a low-side switch and clamped freewheel current."""
    on = period * duty
    off = period - on
    e = m.bemf(rpm) + m.brush_V
    wire = m.resistance + m.leads_ohm
    circuit = wire + m.switch_ohm
    inductance = m.inductance_uH * 1e-6
    t1, t2 = inductance / circuit, inductance / wire
    a, b = (m.bus_V - e) / circuit, -(m.diode_V + e) / wire
    if min(duty, start, rpm, a) < 0 or duty > 1 or period <= 0:
        raise ValueError("Invalid pulse or operation outside the motoring quadrant")
    middle = start - (a - start) * expm1(-on / t1)
    first, sq1 = _moments(on, t1, start, a)
    zero = t2 * log1p(-middle / b)
    if off >= zero:
        free, end = zero, 0.0
    else:
        free = off
        end = max(0.0, b + (middle - b) * exp(-off / t2))
    second, sq2 = _moments(free, t2, middle, b)
    ii = max(0.0, sq1 + sq2)
    charge = first + second
    resistors = circuit * sq1 + wire * sq2
    dissipation = resistors + m.diode_V * second + m.brush_V * charge
    return Pulse(end, charge, ii, max(start, middle), first, dissipation)


def step(m, c, rpm, i, duty, hz, J, refine=1):
    """Predict and correct the mean speed over a carrier including DCM."""
    dt = 1 / hz
    speed = rpm
    for _ in range(refine + 1):
        p = pulse(m, speed, dt, duty, i)
        aero = c.torque(speed)
        # The assumed no-load torque opposes rotation. At rest, the
        # support can balance sub-breakaway torque without reverse motion.
        mechanical = (m.k * (p.integral_As * hz - m.drag_A) - aero) * 1e-3
        out = max(0.0, rpm + mechanical * 30 * dt / (J * pi))
        if out > c.speeds[-1]:
            raise ValueError("Accelerating outside aerodynamic map")
        midpoint = (rpm + out) / 2
        if midpoint == speed:
            break
        speed = midpoint
    return out, p


def pressure_times(c, m, hz, J, duty, history, equilibrium_Pa):
    """At fixed terminal duty, continue with the speed quadrature of mean torque.

    The logged portion resolves individual PWM periods. If the target is
    reached there, interpolate only within the 10 ms observation interval.
    No commands or airflow estimates below the first pressure knot are saved.
    """
    out = {}
    final = history[-1]
    for percent in (90, 95):
        goal = equilibrium_Pa * percent / 100
        end = c.speed_at(goal)
        ts, qs = 0.0, 0.0
        past = 0.0
        for w in history:
            if w["rpm"] >= end:
                ratio = (end - past) / (w["rpm"] - past)
                ts += (w["actual_ms"] - ts) * ratio
                qs += (w["copper_J"] - qs) * ratio
                break
            ts, qs, past = w["actual_ms"], w["copper_J"], w["rpm"]
        else:
            # Convert from d omega / dt to dt / d rpm.
            def costs(x):
                wave = cycle(m, x, hz, duty)
                net = m.k * (wave.mean_A - m.drag_A) - c.torque(x)
                if net <= 0:
                    raise ValueError("Equilibrium prevents reaching pressure fraction")
                dt = J * pi / (30 * 0.001 * net)
                return np.array([dt, dt * wave.copper_W])

            start = final["rpm"]
            step, err = quad_vec(
                costs,
                start,
                end,
                points=[n for n in c.speeds if start < n < end],
                epsrel=2.0e-7,
            )
            if err > 1.0e-5:
                raise ArithmeticError("Time quadrature unresolved")
            ts += 1000 * step[0]
            qs += step[1]
        out[f"t{percent}_ms"] = ts
        out[f"copper_to_{percent}_J"] = qs
    return out


def simulate(c, m, hz, target, J, full_ms=1200, update_ms=10, hold_ms=300, refine=1):
    """Run to the given dwell, recording only performance and diagnostic data.

    A command takes effect on the first carrier boundary at or after a tick.
    Windows are integral periods. Timestamps include the quantization in time.
    """
    if J <= 0 or hold_ms < 0 or hold_ms % update_ms:
        raise ValueError("Check inertia and observation times")
    commands = dict(ramp_update(target, full_ms, update_ms))
    end_ms = max(commands)
    i = rpm = 0.0
    energy = square = shaft_in = loss = 0.0
    peak = highest = highest_window = 0.0
    at_ms = above = over = 0.0
    dt = 1 / hz
    count = 0
    last = 0.0
    length = max(1, round(hz * 0.01))
    window = deque()
    rolling = 0.0
    history = []
    duty = 0.0
    for tick in range(0, end_ms + hold_ms, update_ms):
        if tick in commands:
            duty = pwm_duty(hz, commands[tick])
        stop = ceil((tick + update_ms) * hz / 1000 - 1e-9)
        block = block_peak = block_rms = 0.0
        first = count
        while count < stop:
            n, p = step(m, c, rpm, i, duty, hz, J, refine)
            # The balance residual includes quadrature in speed, not copper losses.
            shaft_in += m.bemf((n + rpm) / 2) * p.integral_As
            rpm = n
            i = p.end_A
            energy += p.source_As * m.bus_V
            loss += p.dissipation_J
            block += p.square_A2s
            square += p.square_A2s
            block_peak = max(block_peak, p.peak_A)
            block_rms = max(block_rms, p.square_A2s * hz)
            if p.square_A2s * hz > highest:
                highest = p.square_A2s * hz
                at_ms = count * dt * 1000
            if p.square_A2s * hz > LIMIT**2:
                above += dt
            if p.square_A2s * hz > 1.0:
                over += dt
            window.append(p.square_A2s)
            rolling += p.square_A2s
            if len(window) > length:
                rolling -= window.popleft()
            if len(window) == length:
                highest_window = max(highest_window, rolling * hz / length)
            count += 1
        peak = max(peak, block_peak)
        last = sqrt(block_rms)
        history.append(
            {
                "tick_ms": tick + update_ms,
                "actual_ms": count * dt * 1000,
                "after_ramp_ms": tick + update_ms - end_ms,
                "rpm": rpm,
                "pa": c(rpm).pa if rpm >= c.speeds[0] else None,
                "rms_A": sqrt(block * hz / (count - first)),
                "max_period_rms_A": last,
                "peak_A": block_peak,
                "copper_J": m.resistance * square,
                "bus_J": energy,
            }
        )
    eq = fixed_pwm(c, m, hz, pwm_duty(hz, target))
    if not eq:
        raise ValueError("Final point exceeds the map or fails to start")
    residual = energy - loss - shaft_in - 0.5 * m.inductance_uH * 1e-6 * i * i
    state = {
        "hz": hz,
        "bus_V": m.bus_V,
        "L_uH": m.inductance_uH,
        "J_kg_m2": J,
        "step_ms": update_ms,
        "full_ms": full_ms,
        "time_to_final_command_ms": end_ms,
        "hold_ms": hold_ms,
        "terminal_duty": pwm_duty(hz, target),
        "peak_A": peak,
        "max_period_rms_A": sqrt(highest),
        "max_period_start_ms": at_ms,
        "max_10ms_rms_A": sqrt(highest_window),
        "window_ms": length * dt * 1000,
        "periods_over_0p95_ms": above * 1000,
        "periods_over_1A_ms": over * 1000,
        "run_rms_A": sqrt(square * hz / count),
        "copper_J": m.resistance * square,
        "bus_J": energy,
        "electrical_residual_J": residual,
        "end_rpm": rpm,
        "steady_rpm": eq["rpm"],
        "steady_Pa": eq["pa"],
        "steady_rms_A": eq["rms_A"],
        "steady_peak_A": eq["peak_A"],
    }
    for row in history:
        t = row["after_ramp_ms"]
        if t in (0, 100, 300):
            state[f"rpm_after_{t}ms"] = row["rpm"]
            state[f"pa_after_{t}ms"] = row["pa"]
            state[f"rms_block_after_{t}ms"] = row["rms_A"]
    state.update(pressure_times(c, m, hz, J, pwm_duty(hz, target), history, eq["pa"]))
    return state, history


def select_command(curve, m, hz, rpm):
    point = steady(curve, m, hz, rpm)
    if not point:
        raise ValueError("Missing speed")
    return max(u for u in range(1001) if pwm_duty(hz, u) <= point["duty"])


def study(root, extra=False):
    path = root / "Analysis"
    meta = json.loads((root / "Checks/print.json").read_text())
    c = Curve.read(path / "Moving/fan_map.csv", AREA)
    inertia = meta["polar_kg_m2"]
    m = Motor()
    rows = []
    histories = []
    for hz in CARRIERS:
        print(meta["part"], hz, flush=True)
        for name, rpm in [
            ("reference", c.speed_at(REFERENCE_PA)),
            ("3kPa", c.speed_at(3000)),
            ("70pct", None),
        ]:
            target = select_command(c, m, hz, rpm) if rpm else 700
            trials = [(m, 1.0, 1200)]
            if extra and name != "70pct" and hz in (HZ[0], 50000, 100000):
                trials.extend(
                    [
                        (m, 1.1, 1200),
                        (m, 1.0, 2400),
                        (m, 1.0, 4800),
                        (replace(m, bus_V=12.6), 1.0, 1200),
                        (replace(m, bus_V=10.5), 1.0, 1200),
                        (replace(m, inductance_uH=5), 1.0, 1200),
                        (replace(m, inductance_uH=50), 1.0, 1200),
                    ]
                )
            if extra and name == "3kPa" and hz in (50000, 100000, 200000):
                for full in (2400, 4800):
                    if hz == 200000:
                        trials.append((m, 1.0, full))
                    for motor in (
                        replace(m, bus_V=12.6),
                        replace(m, inductance_uH=5),
                        replace(m, bus_V=12.6, inductance_uH=5),
                    ):
                        trials.append((motor, 1.0, full))
            for motor, ratio, full in trials:
                state, series = simulate(
                    c, motor, hz, target, inertia * ratio, full_ms=full
                )
                assert abs(state["electrical_residual_J"]) < max(
                    1e-5, state["bus_J"] * 1e-4
                )
                key = {"run": len(rows) + 1, "goal": name, "inertia_scale": ratio}
                rows.append({**key, **state})
                histories.extend({**key, **tick} for tick in series)
    out = path / "Moving/Electrical"
    save(out / "carrier_start.csv", rows)
    save(out / "carrier_history.csv", histories)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("root", type=Path)
    ap.add_argument("--extra", action="store_true")
    study(**vars(ap.parse_args()))
