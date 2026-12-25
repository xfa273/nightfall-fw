"""Compare an optional stationary wall with the same grid and no wall."""

import io
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np
from passage import mesh


def sample(root, wall, solid):
    with redirect_stdout(io.StringIO()):
        mesh(
            root,
            n=14,
            R=15.05,
            lean=14.0,
            root=4.85,
            shroud=0.0,
            gap=0.242,
            roof=0.992,
            t=0.65,
            scale=0.55,
            floor=1.2,
            outer=23,
            profile=True,
            split=True,
            rise=0.14,
            inset=0.65,
            compact=True,
            nose_depth=0.60,
            disc_thickness=0.65,
            rim_depth=0.75,
            sleeve=wall,
            sleeve_solid=solid,
        )
    with np.load(root / "grid.npz") as m:
        return m["r"], m["z"], m["ids"] >= 0


class Sleeve(unittest.TestCase):
    def test_equal_grid_and_space(self):
        wall = (16.22, 16.9, 4.32)
        with tempfile.TemporaryDirectory() as d:
            r, z, base = sample(Path(d) / "empty", wall, False)
            rr, zz, blocked = sample(Path(d) / "sleeve", wall, True)
            np.testing.assert_array_equal(rr, r)
            np.testing.assert_array_equal(zz, z)
            for a in (15.70, 16.22, 16.9, 17):
                self.assertLess(min(abs(r - a)), 1e-7)
            self.assertLess(min(abs(z - wall[-1])), 1e-7)
            rad = (r[:-1] + r[1:])[:, None, None] / 2
            height = (z[:-1] + z[1:])[None, None, :] / 2
            insert = (
                (rad > wall[0]) & (rad < wall[1]) & (height > 0) & (height < wall[-1])
            )
            np.testing.assert_array_equal(blocked, base & ~insert)
            self.assertGreater(base.sum() - blocked.sum(), 50)

    def test_reject_contact_and_thin_wall(self):
        with tempfile.TemporaryDirectory() as d:
            for wall in (
                (16.0, 16.9, 4.32),
                (16.22, 16.62, 4.32),
                (16.22, 17.1, 4.32),
                (16.2, 16.9, 7),
            ):
                with self.assertRaises(ValueError):
                    sample(Path(d) / "invalid", wall, True)
