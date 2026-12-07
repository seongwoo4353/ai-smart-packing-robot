import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import calibrate_rg2_force as calibration  # noqa: E402
from cobot2_sim.rg2_sim import RG2Params, width_table  # noqa: E402

DIGESTIVE_DIAMETER_MM = 70.0


class SimRG2Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = calibration.fixed_cylinder_model()

    def test_width_table_closes_monotonically_over_rg2_range(self):
        _, widths = width_table(self.model)
        self.assertTrue(np.all(np.diff(widths) < 0))
        self.assertGreater(widths[0], 100.0)
        self.assertLess(widths[-1], 1.0)

    def test_squeeze_force_follows_command(self):
        for force_n in (3.0, 10.0, 40.0):
            with self.subTest(force_n=force_n):
                row = calibration.measure(self.model, force_n, 64.0, RG2Params())
                self.assertAlmostEqual(row["contact_n"], force_n, delta=.05 * force_n)
                self.assertAlmostEqual(row["width_mm"], DIGESTIVE_DIAMETER_MM, delta=.5)
                self.assertTrue(row["gripped"])

    def test_no_grip_when_target_is_wider_than_object(self):
        row = calibration.measure(self.model, 10.0, 76.0, RG2Params())
        self.assertAlmostEqual(row["width_mm"], 76.0, delta=.5)
        self.assertFalse(row["gripped"])

    def test_command_rejects_values_outside_real_rg2_limits(self):
        data = calibration._home_data(self.model)
        gripper = calibration.SimRG2(self.model, data)
        for width_mm, force_n in ((-1, 10), (111, 10), (60, 2), (60, 41)):
            with self.subTest(width_mm=width_mm, force_n=force_n), self.assertRaises(ValueError):
                gripper.command(width_mm, force_n)


if __name__ == "__main__":
    unittest.main()
