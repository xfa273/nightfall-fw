import unittest

import numpy as np
from grip_check import Checked, block_order, compare
from scipy.sparse import csc_matrix


class GripReordering(unittest.TestCase):
    def test_partial_cylindrical_gauge(self):
        # Suppress circumferential and vertical translation at node 1.
        perm = block_order(np.array([0, 1, 2, 3, 6, 7, 8]), np.array([2, 0, 1]))
        np.testing.assert_array_equal(perm, [3, 4, 5, 6, 0, 1, 2])
        with self.assertRaises(ValueError):
            block_order(np.array([0, 3, 6]), np.array([0, 0, 1]))

    def test_load_matrix_and_vector(self):
        rng = np.random.default_rng(302)
        x = rng.random((7, 7))
        a = x.T @ x + np.eye(7)
        rhs = rng.random((7, 5))
        solver = Checked(csc_matrix(a), np.array([3, 4, 5, 6, 0, 1, 2]))
        sol = solver.solve(rhs)
        np.testing.assert_allclose(a @ sol, rhs)
        np.testing.assert_allclose(solver.solve(rhs[:, 0]), sol[:, 0])
        self.assertEqual(solver.nrhs, 6)
        self.assertLess(solver.residual, 1.0e-11)

    def test_reject_mismatched_gaps(self):
        r = {
            "rpm": 55000,
            "E_GPa": 1.0,
            "mesh_um": 102,
            "diametral_interference_um": 2,
            "state": "contact",
            "nodes_in_contact": 15,
            "normal_N": 10.0,
            "minimum_friction_ratio": 0.23,
            "max_separation_um": 0.1,
        }
        self.assertEqual(compare([r], [r])["max_abs_ratio"], 0.0)
        with self.assertRaises(ValueError):
            compare([r], [r | {"state": "open"}])
        with self.assertRaises(ArithmeticError):
            compare([r], [r | {"normal_N": 12.0}])
