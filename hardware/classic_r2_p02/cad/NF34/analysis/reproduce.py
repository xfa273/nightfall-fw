"""Rebuild a fresh OpenFOAM case from the published NF34 simulation matrix."""

import argparse
import json
import subprocess
from pathlib import Path

from evaluate import result
from passage import header, mesh, setup
from unsteady import prepare

# (floor, flow L/min, roof Z, rpm, gap, domain radius, mesh factor, steps, dt us)
CASES = {
    "nomLow": (1.2, 4, 1.85, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "lzero": (1.2, 0, 1.85, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "lowSeal": (1.2, 1, 1.85, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "l10": (1.2, 10, 1.85, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "l8k": (1.2, 2.666667, 1.85, 8000, 0.30, 23, 0.92, 2400, 9.375),
    "lowGap": (1.2, 4, 1.85, 12000, 0.42, 23, 0.92, 2400, 6.25),
    "lFine": (1.2, 4, 1.85, 12000, 0.30, 23, 1.13, 3000, 5.0),
    "narrow": (0.8, 4, 1.85, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "nominal": (1.2, 4, 2.55, 12000, 0.30, 23, 0.92, 3200, 6.25),
    "nomZero": (1.2, 0, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "sealing": (1.2, 1, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "flow": (1.2, 10, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "nom8k": (1.2, 2.666667, 2.55, 8000, 0.30, 23, 0.92, 2400, 9.375),
    "nomHigh": (1.2, 4, 4.95, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "tallSeal": (1.2, 1, 4.95, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "tallEqual": (1.2, 4, 4.95, 10900, 0.30, 23, 0.92, 2400, 6.880733945),
    "shortest": (1.2, 4, 1.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "medium": (1.2, 4, 2.15, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "laminar": (1.2, 4, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "base": (0.8, 4, 2.55, 12000, 0.30, 23, 0.92, 3200, 6.25),
    "fine": (0.8, 4, 2.55, 12000, 0.30, 23, 1.19, 3000, 5.0),
    "low": (0.8, 1, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "high": (0.8, 10, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "slow": (0.8, 2.666667, 2.55, 8000, 0.30, 23, 0.92, 2400, 9.375),
    "tall": (0.8, 4, 4.95, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "loose": (0.8, 4, 2.55, 12000, 0.42, 23, 0.92, 2400, 6.25),
    "flat": (0.40, 4, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "shut": (0.8, 0, 2.55, 12000, 0.30, 23, 0.92, 2400, 6.25),
    "tight": (0.8, 4, 2.55, 12000, 0.20, 23, 0.92, 2400, 6.25),
    "extended": (0.8, 4, 2.55, 12000, 0.30, 30, 0.92, 2400, 6.25),
}
# Coarser comparison runs share the same discretization settings.
TRIALS = {
    "ua12_25_2": (12, 25, 2.55),
    "ua12_42_2": (12, 42, 2.55),
    "ua12_25_4": (12, 25, 4.95),
    "xa12_0_2": (12, 0, 2.55),
    "xa8_25_2": (8, 25, 2.55),
}


# Enhanced axial profile. Values are overrides of the NF34L nominal study.
# Speeds in the diameter sweep approximate the same tip speed, not a motor rating.
PROFILES = {
    "refL": {},
    "refH": {"roof": 2.55},
    "refShut": {"q": 0.0},
    "refLeak": {"q": 1.0},
    "refFlow": {"q": 10.0},
    "refSlow": {"rpm": 8000, "q": 2.666667},
    "refMesh": {"scale": 1.16},
    "refSmall": {"R": 14.00, "rpm": 14100},
    "refMid": {"R": 15.35, "rpm": 12800},
    "refRing": {"roof": 2.50, "shroud": 16.27},
    "refAngle": {"lean": 42.0},
    "refBlades": {"n": 16},
    "refRoot": {"root": 4.20},
    "refFloor": {"floor": 0.40},
    "headH": {"roof": 2.55, "rpm": 11720},
    "headTall": {"roof": 4.95, "rpm": 11400},
    "headAngle": {"lean": 42.0, "rpm": 12175},
    "headSmall": {"R": 14.0, "rpm": 14400},
    "headMid": {"R": 15.35, "rpm": 12800, "q": 1.0},
    "headSmallLeak": {"R": 14.0, "rpm": 14400, "q": 1.0},
    "headHLeak": {"roof": 2.55, "rpm": 11720, "q": 1.0},
    "headAngleLeak": {"lean": 42.0, "rpm": 12175, "q": 1.0},
    "headRootLeak": {"root": 4.2, "q": 1.0},
    "headRadial": {"lean": 0.0},
    "headWide": {"outer": 30.0},
    "zoneFine": {"split": True},
    "zoneRoot": {"split": True, "root": 4.20},
    "zoneSmall": {"split": True, "R": 14.0, "rpm": 14400},
    "compact": {"R": 14.0, "rpm": 14100, "root": 4.2},
    "compactLeak": {"R": 14.0, "rpm": 14100, "root": 4.2, "q": 1.0},
    "compactAngle": {"R": 14.0, "rpm": 14100, "root": 4.2, "lean": 38.0},
    "compactFast": {"R": 12.80, "rpm": 15750, "root": 4.2},
    "compactSlow": {"R": 14.0, "rpm": 12000, "root": 4.2},
    "compactSlowLeak": {"R": 14.0, "rpm": 12000, "root": 4.2, "q": 1.0},
    "compactShut": {"R": 14.0, "rpm": 14100, "root": 4.2, "q": 0.0},
    "compactFlow": {"R": 14.0, "rpm": 14100, "root": 4.2, "q": 10.0},
    "compactFine": {"R": 14.0, "rpm": 14100, "root": 4.2, "scale": 1.16},
    "compactZone": {"R": 14.0, "rpm": 14100, "root": 4.2, "split": True, "scale": 0.66},
    "mountCompact": {
        "R": 14.0,
        "rpm": 14100,
        "root": 4.2,
        "split": True,
        "annulus": True,
        "mount": True,
        "scale": 0.66,
    },
    "fastLeak": {"R": 12.8, "rpm": 15750, "root": 4.2, "q": 1.0},
    "mini": {"R": 11.50, "rpm": 17900, "root": 4.2},
    "miniLeak": {"R": 11.50, "rpm": 17900, "root": 4.2, "q": 1.0},
    "ringLeak": {"roof": 2.50, "shroud": 16.27, "q": 1.0},
    "ringMid": {"roof": 2.50, "shroud": 10.5},
    "zoneRing": {"roof": 2.50, "shroud": 16.27, "split": True},
    "long": {"lean": 38.0, "root": 4.20},
    "longLeak": {"lean": 38.0, "root": 4.20, "q": 1.0},
    "fastShut": {"R": 12.80, "rpm": 15750, "root": 4.2, "q": 0.0},
    "fastFloor": {"R": 12.80, "rpm": 15750, "root": 4.2, "floor": 0.4},
    "fastFlow": {"R": 12.80, "rpm": 15750, "root": 4.2, "q": 10.0},
    "fast12": {"R": 12.80, "rpm": 12000, "root": 4.2},
    "fast12Leak": {"R": 12.80, "rpm": 12000, "root": 4.2, "q": 1.0},
    "fastMesh": {"R": 12.8, "rpm": 15750, "root": 4.2, "scale": 1.16},
    "mountFast": {
        "R": 12.80,
        "rpm": 15750,
        "root": 4.2,
        "split": True,
        "annulus": True,
        "mount": True,
        "scale": 0.66,
    },
    # High-head reference. 400 gf over 30 cm² corresponds to 1308 Pa.
    # Model inputs only, with no inferred permissible rpm or duty.
    "liftL": {"rpm": 30000, "q": 10.0},
    "liftSeal": {"rpm": 30000, "q": 2.5},
    "liftZero": {"rpm": 30000, "q": 0.0},
    "liftFlow": {"rpm": 30000, "q": 25.0},
    "liftH": {"rpm": 30000, "roof": 2.55, "q": 10.0},
    "lift4": {"rpm": 30000, "q": 4.0},
    "lift26": {"rpm": 26000, "q": 8.666667},
    "lift34": {"rpm": 34000, "q": 11.333333},
    "liftMesh": {"rpm": 30000, "q": 10.0, "scale": 1.16},
    "liftCompact": {"R": 14.0, "root": 4.2, "rpm": 35250, "q": 10.0},
    "liftFast": {"R": 12.8, "root": 4.2, "rpm": 39375, "q": 10.0},
    "liftRing": {"rpm": 30000, "roof": 2.5, "shroud": 16.27, "q": 10.0},
    "liftRoot": {"rpm": 30000, "root": 4.2, "q": 10.0},
    "bowL": {"rpm": 30000, "q": 10.0, "rise": 0.17},
    "bowLSeal": {"rpm": 30000, "q": 2.5, "rise": 0.17},
    "bowFast": {"rpm": 39375, "q": 10.0, "rise": 0.10, "R": 12.8, "root": 4.20},
    "bowWide": {"rpm": 30000, "q": 10.0, "rise": 0.10, "root": 4.20},
    "headFineDt": {},
    "headGap": {"gap": 0.42, "roof": 1.97},
    "headTight": {"gap": 0.20, "roof": 1.75},
    "zoneL": {"split": True, "scale": 0.66},
    "mountL": {"split": True, "annulus": True, "mount": True, "scale": 0.66},
    "mountH": {
        "split": True,
        "annulus": True,
        "mount": True,
        "scale": 0.66,
        "roof": 2.55,
    },
    "mountLeak": {
        "split": True,
        "annulus": True,
        "mount": True,
        "scale": 0.66,
        "q": 1.0,
    },
}


# Stiffened candidates, with a short rotating band bridging the blade roots.
for label, radius, bore_side, speed in [
    ("R34", 16.27, 5.60, 30000),
    ("R34in", 16.27, 4.20, 30000),
    ("R29", 14.00, 4.20, 35250),
    ("R26", 12.80, 4.20, 39375),
]:
    PROFILES[label] = {
        "R": radius,
        "root": bore_side,
        "rpm": speed,
        "roof": 2.53,
        "shroud": 10.50,
        "band": 0.68,
        "q": 10.0,
    }
    PROFILES[label + "Seal"] = {**PROFILES[label], "q": 2.5}
    if label != "R34":
        PROFILES[label + "Short"] = {**PROFILES[label], "roof": 2.28}

# Match a roughly 1.3 kPa operating point. The very narrow-tip options are
# checked using a stationary outer region. The displacement is a mesh
# sensitivity, not a two-way fluid-structure calculation.
for label, rpm, shift in [
    ("R34", 30000, 0.05),
    ("R29", 34000, 0.05),
    ("R26", 38000, 0.06),
]:
    spec = {**PROFILES[label], "rpm": rpm, "split": True, "rise": shift}
    PROFILES[label + "Head"] = spec
    PROFILES[label + "LowFlow"] = {**spec, "q": 2.5}
    PROFILES[label + "Mesh"] = {**spec, "scale": 1.12}
PROFILES["liftFastZone"] = {**PROFILES["liftFast"], "split": True}
PROFILES["liftZone"] = {**PROFILES["bowL"], "split": True}

# Test the final ring at low leakage, in the full mount, and across tolerances.
# The full models have a coarser mesh. Compare to exactly the same grid
# density with a single periodic passage before attributing changes to the mount.
for label in ("R34", "R29", "R26"):
    reference = PROFILES[label + "Head"]
    coarse = {**reference, "scale": 0.66}
    PROFILES[label + "Coarse"] = coarse
    PROFILES[label + "Mount"] = {**coarse, "annulus": True, "mount": True}
for label, changes in {
    "MountLeak": {"q": 2.5, "scale": 0.66, "annulus": True, "mount": True},
    "Shut": {"q": 0.0},
    "Flow": {"q": 25.0},
    "Nominal": {"rise": 0.0},
    "Wide": {"outer": 30.0},
    "LowFloor": {"floor": 0.40},
    "Gap": {"gap": 0.42, "roof": 2.65},
    "Tight": {"gap": 0.20, "roof": 2.43},
    "HalfDt": {},
    "12k": {"rpm": 12000, "q": 4.0, "rise": 0.008},
    "20k": {"rpm": 20000, "q": 6.666667, "rise": 0.021},
    "26k": {"rpm": 26000, "q": 8.666667, "rise": 0.035},
    "ExtendedBand": {"shroud": 13.0},
    "Covered": {"shroud": 16.27},
    "ExtendedLeak": {"shroud": 13.0, "q": 2.5},
    "CoveredLeak": {"shroud": 16.27, "q": 2.5},
    "WideBand": {"shroud": 15.30},
    "WideBandLeak": {"shroud": 15.30, "q": 2.5},
    "16Vanes": {"n": 16},
    "Swept": {"lean": 42.0},
    "Flat": {"roof": 2.28},
    "Inboard": {"root": 4.20},
    "Straight": {"lean": 0.0},
    "8Vanes": {"n": 8},
    "Long": {},
    "LongLeak": {"q": 2.5},
}.items():
    PROFILES["R34" + label] = {**PROFILES["R34Head"], **changes}

# Refine near the same pressure after the baseline R26/29Head runs.
PROFILES["R29Equal"] = {**PROFILES["R29Head"], "rpm": 36200, "rise": 0.057}
PROFILES["R26Equal"] = {**PROFILES["R26Head"], "rpm": 40100, "rise": 0.062}

# Manufacturing alternative with unrestricted access from below. Also check
# the cost of a stationary cover over the upper face of the main rotor.
for label, changes in {
    "CloseCover": {"shield": 0.70},
    "FarCover": {"shield": 1.80},
    "OpenLow": {"root": 3.05, "shroud": 0.0, "roof": 1.55, "rise": 0.07},
    "OpenMid": {"root": 3.30, "shroud": 0.0, "roof": 1.65, "rise": 0.08},
    "OpenHigh": {"root": 3.50, "shroud": 0.0, "roof": 1.85, "rise": 0.10},
}.items():
    for suffix, q in (("", 10.0), ("Leak", 2.5)):
        PROFILES["R34" + label + suffix] = {**PROFILES["R34Head"], **changes, "q": q}

# Repeat the robustness checks at small leakage. A second speed for a
# fully covered passage brackets the short-ring pressure at the same flow.
for label, changes in {
    "LeakMesh": {"scale": 1.12},
    "LeakHalfDt": {},
    "LeakWide": {"outer": 30.0},
    "LeakNoBend": {"rise": 0.0},
    "LeakLowFloor": {"floor": 0.40},
    "LeakTight": {"gap": 0.20, "roof": 2.43},
    "LeakGap": {"gap": 0.42, "roof": 2.65},
    "LeakClosedMatch": {"shroud": 16.27, "rpm": 30700, "rise": 0.07},
}.items():
    PROFILES["R34" + label] = {**PROFILES["R34LowFlow"], **changes}

# Match the tested 1.3 kPa range with a short, accessible impeller. The
# open wheel needs no front ring, so the z-grid break can align with its nose.
for tag, changes in {
    "Leak": {},
    "Head": {"q": 10.0},
    "Shut": {"q": 0.0},
    "Flow": {"q": 25.0},
    "Mesh": {"scale": 1.12},
    "HalfDt": {},
    "Coarse": {"scale": 0.66},
    "Mount": {"scale": 0.66, "annulus": True, "mount": True},
    "Tight": {"gap": 0.20, "roof": 1.45},
    "Gap": {"gap": 0.42, "roof": 1.67},
    "Floor": {"floor": 0.40},
    "Short": {"rpm": 31600, "roof": 1.40, "band": 0.50, "rise": 0.06},
    "Wide": {"outer": 30.0},
    "Long": {},
}.items():
    PROFILES["U34" + tag] = {
        **PROFILES["R34OpenLowLeak"],
        "rpm": 31000,
        "band": 0.65,
        "rise": 0.075,
        **changes,
    }

# Resolve the axisymmetric hub contour to test the simplified rear surface.
for key, prefix, shape in [
    ("U34", "U34Leak", [2.90, 2.50, 6.80, 7.50]),
    ("R34", "R34LowFlow", [1.30, 0.58, 5.30, 7.20]),
]:
    for suffix, q in (("Shoulder", 2.5), ("ShoulderFlow", 10.0)):
        PROFILES[key + suffix] = {**PROFILES[prefix], "q": q, "shoulder": shape}

# Fixed low leakage, with a change of speed or one geometric parameter at a time.
# Approximate the change in rim displacement by centrifugal scaling.
for speed in (12000, 20000, 26000):
    PROFILES[f"U34Speed{speed // 1000}"] = {
        **PROFILES["U34Leak"],
        "rpm": speed,
        "rise": 0.075 * (speed / 31000) ** 2,
    }
for tag, changes in {
    "Eight": {"n": 8},
    "Ten": {"n": 10},
    "Fourteen": {"n": 14},
    "Straight": {"lean": 0.0},
    "Lean15": {"lean": 15.0},
    "Lean35": {"lean": 35.0},
    "Root": {"root": 4.20},
    "NoBend": {"rise": 0.0},
}.items():
    PROFILES["U34" + tag] = {**PROFILES["U34Leak"], **changes}

# Interpolate the 0.085 mm pressure-loaded structural solutions.
# Columns in mm: radius, average axial rise, radial shifts at vane and disc.
DEFLECTIONS = {
    "U34": [
        [2.1, 0.0, 0.0, 0.0],
        [3.5, 0.00252, 0.00864, 0.00311],
        [5.0, 0.00675, 0.00978, 0.00441],
        [5.9, 0.00991, 0.01113, 0.00503],
        [7.0, 0.01477, 0.01296, 0.00572],
        [9.0, 0.02493, 0.01563, 0.00699],
        [11.0, 0.03612, 0.01772, 0.00809],
        [13.0, 0.04831, 0.01934, 0.00875],
        [15.0, 0.06108, 0.02023, 0.00902],
        [16.27, 0.06917, 0.02019, 0.00892],
        [16.55, 0.07069, 0.00909, 0.00909],
    ],
    "R34": [
        [2.1, 0.0, 0.0, 0.0],
        [3.5, 0.00272, 0.00272, 0.00272],
        [5.0, 0.00775, 0.00423, 0.00423],
        [5.9, 0.01234, 0.01749, 0.00503],
        [7.0, 0.01811, 0.01687, 0.0057],
        [9.0, 0.02605, 0.01557, 0.00719],
        [11.0, 0.03261, 0.0159, 0.00828],
        [13.0, 0.04017, 0.02025, 0.00894],
        [15.0, 0.04849, 0.02278, 0.00917],
        [16.27, 0.05397, 0.02312, 0.00907],
        [16.55, 0.05498, 0.00905, 0.00905],
    ],
}
for code, displacements in DEFLECTIONS.items():
    loaded = {
        **PROFILES[code + "Shoulder"],
        "deflection": displacements,
        "rise": displacements[-1][1],
    }
    PROFILES[code + "Loaded"] = loaded
    PROFILES[code + "Assembled"] = {**loaded, "annulus": True, "mount": True}
PROFILES["R34Laminar"] = {**PROFILES["R34LowFlow"], "laminar": True}
PROFILES["U34Laminar"] = {**PROFILES["U34Leak"], "laminar": True}
PROFILES["U34Speed12Fine"] = {**PROFILES["U34Speed12"]}

# Hold the speed fixed and compare low and moderate leakage. The shortest
# geometry here puts the lower hub face at Z=0.60 (top of the plate).
for tag, height, bow in [("H110", 1.10, 0.068), ("H090", 0.90, 0.060)]:
    for suffix, q in (("", 2.5), ("Flow", 10.0)):
        PROFILES["U34" + tag + suffix] = {
            **PROFILES["U34Leak"],
            "q": q,
            "roof": round(height + 0.30, 2),
            "rise": bow,
            "band": round(height - 0.60, 2),
        }

# Check for an interaction between the three small single-parameter gains.
# The alternatives here still use the same plate, shaft and diametral gap.
for prefix, tag in (("Leak", "Dense"), ("H110", "DenseLow")):
    for suffix, q in (("", 2.5), ("Flow", 10.0)):
        PROFILES["U34" + tag + suffix] = {
            **PROFILES["U34" + prefix],
            "n": 14,
            "lean": 15.0,
            "q": q,
        }

# Increase the minimum distance between neighboring blades on the 14-vane
# design. Compare it with a 12-vane control and isolate turbulence sensitivity.
for tag, changes in {"DenseWide": {"root": 4.20}, "LeanLow": {"n": 12}}.items():
    for suffix, q in (("", 2.5), ("Flow", 10.0)):
        PROFILES["U34" + tag + suffix] = {**PROFILES["U34DenseLow"], **changes, "q": q}
PROFILES["U34DenseLaminar"] = {**PROFILES["U34DenseLow"], "laminar": True}
PROFILES["U34DenseFine"] = {**PROFILES["U34DenseLow"], "scale": 1.12}

# Audit the wide-inlet 14-vane alternative across the same leakage envelope.
for suffix, changes in {
    "Shut": {"q": 0.0},
    "High": {"q": 25.0},
    "Mesh": {"scale": 1.12},
    "Shoulder": {"shoulder": [2.90, 2.50, 6.80, 7.50]},
    "Laminar": {"laminar": True},
}.items():
    PROFILES["U34DenseWide" + suffix] = {**PROFILES["U34DenseWide"], **changes}

# Read back from deform.py on the 14-vane sector with mapped pressure loads.
DEFLECTIONS["U34DenseWide"] = [
    [2.1, 0.0, 0.0, 0.0],
    [3.5, 0.00209, 0.00306, 0.00306],
    [5.0, 0.00652, 0.01161, 0.00465],
    [5.9, 0.01035, 0.01232, 0.0054],
    [7.0, 0.01594, 0.01372, 0.00608],
    [9.0, 0.02734, 0.0158, 0.00731],
    [11.0, 0.03954, 0.01756, 0.0083],
    [13.0, 0.05254, 0.01886, 0.00896],
    [15.0, 0.06621, 0.01954, 0.00924],
    [16.27, 0.07487, 0.01955, 0.00913],
    [16.55, 0.07651, 0.0093, 0.0093],
]
PROFILES["U34DenseWideLoaded"] = {
    **PROFILES["U34DenseWideShoulder"],
    "deflection": DEFLECTIONS["U34DenseWide"],
    "rise": DEFLECTIONS["U34DenseWide"][-1][1],
}
PROFILES["U34DenseWideAssembled"] = {
    **PROFILES["U34DenseWideLoaded"],
    "mount": True,
    "annulus": True,
}

# Paired low-leakage checks. Shift the disc, vanes and nose at fixed vane
# height, holding the top of the hub fixed at Z6.20. MatchHead is a direct
# calculation at the same 2.5 L/min with a small speed adjustment.
PROFILES["U34Five"] = {**PROFILES["U34Leak"], "q": 5.0}
for label, changes in {
    "Five": {"q": 5.0},
    "Tight": {"gap": 0.20, "roof": 1.30},
    "Gap": {"gap": 0.42, "roof": 1.52},
    "MatchHead": {"rpm": 31100, "rise": 0.068 * (31100 / 31000) ** 2},
    "Wide": {"outer": 30.0},
    "Floor": {"floor": 0.40},
    "HalfDt": {},
    "Speed12Fine": {"rpm": 12000, "rise": 0.068 * (12000 / 31000) ** 2},
    "Speed20": {"rpm": 20000, "rise": 0.068 * (20000 / 31000) ** 2},
    "Speed26": {"rpm": 26000, "rise": 0.068 * (26000 / 31000) ** 2},
    "Long": {},
}.items():
    PROFILES["U34DenseWide" + label] = {**PROFILES["U34DenseWide"], **changes}

# The 5 L/min points had higher local Courant numbers than their neighbors.
# Retest with three times as many steps, keeping the mesh and duration fixed.
for base in ("U34Five", "U34DenseWideFive"):
    PROFILES[base + "Fine"] = {**PROFILES[base]}

# The first screen used simpleFoam only. Retain these separately from transients.
SCREEN = {}
for n in [8, 12, 16]:
    for lean in [0, 25, 42]:
        for roof in [2.55, 4.95]:
            SCREEN[f"a{n}_{lean}_{int(roof)}"] = {
                "n": n,
                "lean": float(lean),
                "roof": roof,
            }
for radius in [14.0, 15.35, 16.35]:
    for lean in [-20, 0, 25, 42]:
        for roof in [1.85, 2.55]:
            SCREEN[f"c{int(radius)}_{lean}_{int(roof)}"] = {
                "R": radius,
                "lean": float(lean),
                "roof": roof,
                "steps": 900,
            }
for root in [4.2, 6.6]:
    for lean in [0, 25]:
        SCREEN[f"d{int(root)}_{lean}"] = {
            "root": root,
            "lean": float(lean),
            "steps": 900,
        }
for shroud in [10.5, 16.35]:
    for roof in [3.05, 4.95]:
        SCREEN[f"s{int(shroud)}_{int(roof)}"] = {
            "lean": 20.0,
            "roof": roof,
            "shroud": shroud,
        }


def case_parameters(name, directory):
    if name in SCREEN:
        spec, _, _ = case_parameters("ua12_25_2", directory)
        spec.update(SCREEN[name], case=directory / name)
        return spec, 0.0, 0
    if name in PROFILES:
        spec, dt, steps = case_parameters("nomLow", directory)
        spec.update(profile=True, R=16.27, case=directory / ("pre_" + name))
        spec.update(PROFILES[name])
        steps = 3000 if spec["scale"] > 1.0 else 2400
        if name in (
            "headFineDt",
            "R34HalfDt",
            "R26Equal",
            "R29Equal",
            "R34LeakHalfDt",
            "U34HalfDt",
            "U34Speed12Fine",
            "U34DenseWideHalfDt",
            "U34DenseWideSpeed12Fine",
        ):
            steps = 4800
        if name.endswith(("Loaded", "Assembled")):
            steps = 3600
        if name in ("U34FiveFine", "U34DenseWideFiveFine"):
            steps = 7200
        if name == "R34Inboard":
            # Initial 800-step run failed at a local Courant number above 6.
            steps = 9600
        if name == "R29Mesh":
            # The first fine-grid run was unstable just before three turns.
            steps = 9000
        dt = 180 / spec["rpm"] / steps
        if name in ("R34Long", "R34LongLeak", "U34Long", "U34DenseWideLong"):
            steps = 6400  # Eight revolutions at the same time step.
        return spec, dt, steps
    if name in TRIALS:
        n, lean, roof = TRIALS[name]
        floor, q, rpm, gap, outer, scale, steps, dt = (
            0.8,
            4.0,
            12000,
            0.3,
            23.0,
            0.78,
            2000,
            7.5,
        )
        R = 16.35
        iterations = 1000
    else:
        floor, q, roof, rpm, gap, outer, scale, steps, dt = CASES[name]
        n, lean, R, iterations = 12, 25, 16.30, 800
    spec = {
        "case": directory / ("pre_" + name),
        "n": n,
        "R": R,
        "lean": float(lean),
        "root": 5.6,
        "shroud": 0.0,
        "gap": gap,
        "roof": roof,
        "t": 0.70,
        "scale": scale,
        "floor": floor,
        "outer": float(outer),
        "rpm": rpm,
        "q": float(q),
        "steps": iterations,
        "order": 1,
        "laminar": name == "laminar",
    }
    return spec, dt / 1e6, steps


def run(d, tool, log):
    with (d / log).open("w") as fp:
        subprocess.run(
            [tool, "-case", str(d)], stdout=fp, stderr=subprocess.STDOUT, check=True
        )
    if tool == "checkMesh" and "Mesh OK" not in (d / log).read_text():
        raise ValueError(f"Mesh validation failed for {d}")


def solve(d, tool, ranks):
    if ranks == 1:
        run(d, tool, "log")
        return
    # Keep each axial column together in a full-wheel Open MPI run.
    assert ranks in (4, 8)
    (d / "system/decomposeParDict").write_text(
        header("decomposeParDict")
        + f"numberOfSubdomains {ranks};\nmethod simple;\n"
        + f"simpleCoeffs {{ n ({ranks // 2} 2 1); delta 0.001; }}\n"
    )
    run(d, "decomposePar", "log_decompose")
    mpi = ["mpirun", "-np", str(ranks), "--bind-to", "none"]
    with (d / "log").open("w") as fp:
        subprocess.run(
            [*mpi, tool, "-parallel", "-case", str(d)],
            stdout=fp,
            stderr=subprocess.STDOUT,
            check=True,
        )
    with (d / "log_reconstruct").open("w") as fp:
        subprocess.run(
            ["reconstructPar", "-latestTime", "-case", str(d)],
            stdout=fp,
            stderr=subprocess.STDOUT,
            check=True,
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "name",
        choices=sorted(CASES.keys() | TRIALS.keys() | PROFILES.keys() | SCREEN.keys()),
    )
    parser.add_argument("directory", type=Path)
    parser.add_argument("--prepare-only", action="store_true")
    parser.add_argument(
        "--ranks",
        type=int,
        choices=(1, 4, 8),
        default=1,
        help="Local Open MPI for full wheels only",
    )
    args = parser.parse_args()
    spec, dt, steps = case_parameters(args.name, args.directory)
    if args.ranks > 1:
        if not spec.get("annulus"):
            parser.error("Use multiple ranks on full wheels only.")
        spec["mpi_ranks"] = args.ranks
    d = spec["case"]
    dest = args.directory / args.name
    if dest.exists():
        raise FileExistsError(dest)
    d.mkdir(parents=True)
    mesh(**spec)
    setup(**spec)
    (d / "conditions.json").write_text(json.dumps(spec, default=str, indent=2))
    if args.prepare_only:
        return
    run(d, "checkMesh", "meshlog")
    solve(d, "simpleFoam", args.ranks)
    if not steps:
        print(json.dumps(result(d), indent=2))
        return
    prepare(d, dest, dt, steps)
    solve(dest, "pimpleFoam", args.ranks)
    print(json.dumps(result(dest), indent=2))


if __name__ == "__main__":
    main()
