"""Local consistency checks independent of rotor mesh generation."""

import unittest

import numpy as np
from spin import Wheel


def element():
    one = Wheel.__new__(Wheel)
    one.x = 0.001 * np.array([[0.0, 0.0, 0.0], [1, 0, 0], [0, 1, 0], [0, 0, 1]])
    one.t = np.array([[0, 1, 2, 3]])
    one.G = 1000.0 * np.array([[[-1.0, -1, -1], [1, 0, 0], [0, 1, 0], [0, 0, 1]]])
    one.vol = np.array([1e-9 / 6])
    one.dm = 1190 * one.vol
    one.mc = (np.eye(4) + 1) / 20
    one.la = 8.64e8
    one.mu = 3.70e8
    one.air = np.array([0.12, -0.1, 0.0, 0.0003])
    one.dofs = np.arange(12)[None, :]
    one.irow = np.repeat(one.dofs, 12, axis=1).ravel()
    one.icol = np.tile(one.dofs, (1, 12)).ravel()
    return one


class Nonlinear(unittest.TestCase):
    def test_jacobian(self):
        rng = np.random.default_rng(23904)
        e = element()
        u = 1.3e-5 * rng.normal(size=e.x.shape)
        _, K = e.evaluate(u, 64000, 1.0)
        self.assertLess(np.linalg.norm((K - K.T).data), 1e-8)
        for _ in range(4):
            v = rng.normal(size=e.x.shape)
            h = 1.0e-9
            df = (
                e.evaluate(u + h * v, 64000, 1.0, False)
                - e.evaluate(u - h * v, 64000, 1.0, False)
            ) / (2 * h)
            self.assertLess(
                np.linalg.norm(df - K @ v.ravel()) / np.linalg.norm(df), 1e-9
            )

    def test_rigid_motion(self):
        e = element()
        v = 0.59
        T = np.array(
            [[np.cos(v), -np.sin(v), 0.0], [np.sin(v), np.cos(v), 0.0], [0, 0, 1.0]]
        )
        u = e.x @ T.T - e.x + np.array([0.0004, -0.00025, 0.0001])
        _, S = e.stress(u)
        self.assertLess(np.max(np.abs(S)), 1e-5)

    def test_shaft_tip_stays_at_fixed_mount_height(self):
        from sector import engaged_nodes

        r = np.array([0.485, 0.485, 0.485, 0.485, 0.485, 0.485, 0.70]) * 0.001
        z = np.array([3.2, 3.25, 3.3, 3.34, 3.35, 5.6, 5.6]) * 0.001
        np.testing.assert_array_equal(engaged_nodes(r, z, 0.97), [2, 3, 4, 5])
        np.testing.assert_array_equal(engaged_nodes(r, z, 0.97, 0.25), [4, 5])
        np.testing.assert_array_equal(engaged_nodes(r, z, 0.97, 0.35), [1, 2, 3, 4, 5])
        with self.assertRaises(ValueError):
            engaged_nodes(r, z, 0.97, 0)

    def test_spin_load(self):
        e = element()
        rpm = 30000
        f = e.evaluate(np.zeros_like(e.x), rpm, 0.0, False)
        expected = -((rpm * np.pi / 30) ** 2) * e.x.mean(axis=0) * e.dm[0]
        expected[2] = 0
        np.testing.assert_allclose(f.reshape(-1, 3).sum(axis=0), expected, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
