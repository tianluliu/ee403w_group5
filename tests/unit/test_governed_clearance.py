"""Local-grid regression with the installed axle and adopted stop bounds."""

import math
import unittest

import _bootstrap
from lidar_robot.governed_clearance import governed_sweep_clear
from lidar_robot.kinematics import Twist
from lidar_robot.recovery_geometry import AxleEnvelope, departure_heading
from lidar_robot.validated_geometry import ValidatedGeometry


class GovernedClearanceTests(unittest.TestCase):
    profile = ValidatedGeometry(AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02),
                                0.10, 0.10, 0.80, 0.80, "wheel-feedback-v5")

    def test_clear_corner_and_unknown_or_occupied_stopping_sweep(self):
        for sign in (-1, 1):
            for value in (-1, 100):
                cells = [0] * 6400
                args = (0.05, 80, 80, cells), (2.0, 2.0, 0.0), Twist(0.035, sign * 0.086), self.profile
                self.assertTrue(governed_sweep_clear(*args))
                cells[(40 + sign * 6) * 80 + 47] = value
                self.assertFalse(governed_sweep_clear(*args))

    def test_narrow_corridor_with_inadequate_stopping_sweep_blocks_curve(self):
        cells = [100 if not 32 <= j < 48 else 0 for j in range(80) for _ in range(80)]
        self.assertFalse(governed_sweep_clear((0.05, 80, 80, cells), (2.0, 2.0, 0.0),
                                              Twist(0.035, 0.08), self.profile))

    def test_departure_follows_blocked_prefix_before_branching(self):
        self.assertEqual(departure_heading([(0, 0), (0.4, 0), (0.4, 1)], (0, 0)), 0.0)
        self.assertAlmostEqual(departure_heading([(0, 0), (0, 0.4)], (0, 0)), math.pi / 2)
        self.assertIsNone(departure_heading([(1, 0), (1, 1)], (0, 0)))
