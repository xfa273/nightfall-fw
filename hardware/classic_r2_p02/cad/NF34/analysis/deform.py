"""Sample the loaded, single-sector rotor for a second aerodynamic calculation."""

import argparse
import json
from pathlib import Path

import numpy as np


def sample(path):
    with np.load(path) as f:
        assert bool(f["cyclic"])
        height, vanes = {
            "U34Shoulder.csv": (1.25, 12),
            "R34Shoulder.csv": (2.23, 12),
            "U34DenseWideShoulder.csv": (1.10, 14),
        }[str(f["load_file"])]
        assert int(f.get("sector_copies", 12)) == vanes
        x, y, z = f["xyz_mm"]
        ux, uy, uz = f["displacement_mm"]
    r = np.hypot(x, y)
    ur = (x * ux + y * uy) / r
    # R, axial displacement, vane and disc radial displacements. All in mm.
    rows = [[2.1, 0.0, 0.0, 0.0]]
    for radius in (3.5, 5.0, 5.9, 7.0, 9.0, 11.0, 13.0, 15.0, 16.27, 16.55):
        sel = abs(r - radius) < (0.1 if radius < 16.55 else 0.01)
        low = sel & (z < 0.20)
        high = sel & (z > height) & (z < height + 0.70)
        assert high.any()
        # Within the eye or outside the tips there need not be a vane.
        if not low.any():
            low = high
        axial = (uz[low].mean() + uz[high].mean()) / 2
        rows.append([radius, axial, ur[low].mean(), ur[high].mean()])
    return np.around(rows, 5).tolist()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("npz", type=Path)
    print(json.dumps(sample(parser.parse_args().npz)))
