"""Synthetic regressions for the two-rotor air-model sensitivity."""

import unittest

from gas_match import SPEEDS, pair_tables, paired_curve, pressure_table


class GasPairs(unittest.TestCase):
    def setUp(self):
        self.fixed = {}
        self.gas = {}
        for code, load in [("C140", 0.58), ("M150", 0.70)]:
            for n in SPEEDS:
                k = f"N{code}R{n}"
                x = n / 54
                a = {
                    "case": "D" + k[1:],
                    "rpm": n * 1000,
                    "flow_L_min": round(x * 4.27, 5),
                    "suction_Pa": 3500 * x * x,
                    "torque_mNm": load * x**1.8,
                    "axial_N": -1.8 * x * x,
                }
                self.fixed[k] = a
                self.gas["G" + k] = {
                    **a,
                    "source": k,
                    "moving_grid": "True",
                    "wall_K": "",
                    "revs": "15",
                    "suction_Pa": 3250 * x * x,
                }

    def test_pressure(self):
        rows = list(pair_tables(self.fixed, self.gas))
        self.assertEqual(len(rows), 8)
        self.assertAlmostEqual(rows[0]["change_pct_Pa"], 100 * (3250 / 3500 - 1))
        curves = {k: paired_curve(self.fixed, self.gas, k) for k in ["C140", "M150"]}
        a, b = list(
            pressure_table(curves, targets=(3000, 1.0e6), frequencies=(100000,))
        )
        for result in (a, b):
            self.assertAlmostEqual(result["C_rpm"], result["P_rpm"])
            self.assertAlmostEqual(result["C_q"], result["C_rpm"] * 4.27 / 54000)
            self.assertGreater(result["reduction_pct_copper_W"], 0)
            self.assertAlmostEqual(
                result["reduction_pct_torque"], 100 * (1 - 0.58 / 0.70)
            )
        self.assertGreater(b["C_rpm"], a["C_rpm"])
        self.assertAlmostEqual(b["C_rpm"], 54000 * (3000 / 3250) ** 0.5)

    def test_pairing(self):
        a = self.gas["GNC140R54"]
        a["wall_K"] = "294.16"
        with self.assertRaises(ValueError):
            paired_curve(self.fixed, self.gas, "C140")
        a["flow_L_min"] = 0
        with self.assertRaises(ValueError):
            list(pair_tables(self.fixed, self.gas))
        a["moving_grid"] = "False"
        self.assertEqual(len(list(pair_tables(self.fixed, self.gas))), 7)
