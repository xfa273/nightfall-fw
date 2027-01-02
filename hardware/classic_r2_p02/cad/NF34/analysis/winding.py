"""Periodic DC motor current with a low-side PWM switch and flyback diode.

Model of the fan branch only.  No I/O with the controller.  The switching and
friction parameters are scenarios for design, not ratings or measured values.
All currents are positive from VBAT_SW through the motor to Q3 (or D4).
"""

from dataclasses import asdict, dataclass
from math import exp, expm1, log1p, pi, sqrt


@dataclass(frozen=True)
class Motor:
    k: float = 1.09  # mNm/A = mV/(rad/s); use the same constant in both equations
    resistance: float = 3.30  # ohms, lumped terminal resistance
    inductance_uH: float = 20.0
    drag_A: float = 0.060  # load-independent torque loss divided by k
    bus_V: float = 11.10  # at branch, under load
    switch_ohm: float = 0.037
    leads_ohm: float = 0.050
    diode_V: float = 0.40
    brush_V: float = 0.0  # additional constant drop; default lumped into R

    def __post_init__(self):
        if (
            min(self.k, self.resistance, self.inductance_uH, self.bus_V, self.diode_V)
            <= 0
        ):
            raise ValueError("Positive motor parameters and diode voltage required")
        if min(self.switch_ohm, self.leads_ohm, self.drag_A, self.brush_V) < 0:
            raise ValueError("Negative parasitics")

    def bemf(self, rpm):
        return self.k * 1e-3 * pi * rpm / 30


@dataclass(frozen=True)
class Period:
    duty: float
    mean_A: float
    rms_A: float
    peak_A: float
    valley_A: float
    source_A: float
    idle_fraction: float
    copper_W: float
    diode_W: float
    switch_W: float

    def power_balance(self, m, rpm):
        inputs = m.bus_V * self.source_A
        losses = (
            self.copper_W
            + self.diode_W
            + self.switch_W
            + m.leads_ohm * self.rms_A**2
            + m.brush_V * self.mean_A
        )
        converted = m.bemf(rpm) * self.mean_A
        return inputs - losses - converted

    def report(self, m, rpm):
        return {
            "rpm": rpm,
            **asdict(self),
            "bus_W": m.bus_V * self.source_A,
            "shaft_W": m.bemf(rpm) * (self.mean_A - m.drag_A),
            "motor_loss_W": self.copper_W
            + m.drag_A * m.bemf(rpm)
            + self.mean_A * m.brush_V,
        }


def _moments(dt, tau, initial, equilibrium):
    """Integrals of i and i² over an affine RL segment."""
    u = initial - equilibrium
    first = -tau * u * expm1(-dt / tau)
    second = -0.5 * tau * u**2 * expm1(-2 * dt / tau)
    return (
        dt * equilibrium + first,
        dt * equilibrium**2 + 2 * equilibrium * first + second,
    )


def cycle(m, rpm, hz, duty):
    """Steady current for one carrier period at constant speed; DCM or CCM."""
    if not (0 <= duty <= 1 and hz > 0 and rpm >= 0):
        raise ValueError("Check rpm, frequency and duty")
    series = m.resistance + m.leads_ohm
    active = series + m.switch_ohm
    e = m.bemf(rpm) + m.brush_V
    ton, toff = duty / hz, (1 - duty) / hz
    t1 = m.inductance_uH * 1e-6 / active
    t2 = m.inductance_uH * 1e-6 / series
    a, b = (m.bus_V - e) / active, -(m.diode_V + e) / series
    if duty == 0 or a <= 0:
        # No regenerative operation modelled above the open-circuit speed.
        return Period(duty, 0, 0, 0, 0, 0, 1, 0, 0, 0)
    ya, yb = -expm1(-ton / t1), -expm1(-toff / t2)
    valley = max(0.0, (a * ya * exp(-toff / t2) + b * yb) / (ya + yb - ya * yb))
    peak = valley + (a - valley) * ya
    free = min(toff, t2 * log1p(-peak / b))
    ion, sqon = _moments(ton, t1, valley, a)
    ioff, sqoff = _moments(free, t2, peak, b)
    ms = max(0.0, (sqon + sqoff) * hz)
    return Period(
        duty,
        (ion + ioff) * hz,
        sqrt(ms),
        peak,
        valley,
        ion * hz,
        (toff - free) * hz,
        m.resistance * ms,
        m.diode_V * ioff * hz,
        m.switch_ohm * sqon * hz,
    )


def _bisect(predicate, low, high, steps=38):
    """Largest value satisfying a monotone predicate, inclusive on the left."""
    for _ in range(steps):
        x = (low + high) / 2
        if predicate(x):
            low = x
        else:
            high = x
    return low


def at_speed(m, hz, rpm, torque_mNm):
    """Find duty at a given rotor load. Return None if bus voltage is insufficient."""
    if torque_mNm < 0:
        raise ValueError("Nonnegative shaft load required")
    target = torque_mNm / m.k + m.drag_A
    if cycle(m, rpm, hz, 1).mean_A < target:
        return None
    duty = _bisect(lambda x: cycle(m, rpm, hz, x).mean_A <= target, 0, 1)
    return cycle(m, rpm, hz, duty)


def under_limit(m, hz, rpm, limit_A):
    """Highest feasible duty by winding RMS at a fixed speed (including stall)."""
    if limit_A <= 0:
        raise ValueError("Positive RMS bound required")
    full = cycle(m, rpm, hz, 1)
    if full.rms_A <= limit_A:
        return full
    duty = _bisect(lambda x: cycle(m, rpm, hz, x).rms_A <= limit_A, 0, 1)
    return cycle(m, rpm, hz, duty)


def equilibrium(m, hz, torque, duty):
    """Solve for rpm at constant duty, with torque(rpm) in mNm."""

    def accelerates(rpm):
        return m.k * (cycle(m, rpm, hz, duty).mean_A - m.drag_A) >= torque(rpm)

    rpm = _bisect(accelerates, 0, m.bus_V / m.bemf(1))
    return rpm, cycle(m, rpm, hz, duty)


def reachable(m, hz, torque, limit_A, cap_rpm, bins=100):
    """First equilibrium on acceleration with RMS-limited drive, or a lower cap.

    Multiple roots can occur when EMF suppresses the high current pulses. A
    higher equilibrium beyond an inaccessible speed band is not a valid design.
    """

    def margin(rpm):
        drive = under_limit(m, hz, rpm, limit_A)
        return (drive.mean_A - m.drag_A) * m.k - torque(rpm)

    if margin(0) <= 0:
        return 0, None
    rpm = 0
    for i in range(1, bins + 1):
        next_rpm = cap_rpm * i / bins
        if margin(next_rpm) < 0:
            rpm = _bisect(lambda x: margin(x) >= 0, rpm, next_rpm)
            break
        rpm = next_rpm
    return rpm, at_speed(m, hz, rpm, torque(rpm))
