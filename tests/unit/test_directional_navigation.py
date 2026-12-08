"""Departure feasibility regressions for the physical v5 envelope."""

import math
import unittest

from _bootstrap import REPO_ROOT  # noqa: F401
from lidar_robot.directional_navigation import DirectionalPlanner, Grid
from lidar_robot.recovery_geometry import AxleEnvelope
from lidar_robot.validated_geometry import ValidatedGeometry
from lidar_robot.wheel_feedback import FEEDBACK_PROFILE


class DirectionalNavigationTests(unittest.TestCase):
    def setUp(self):
        self.grid = Grid(100, 100, 0.05, [0] * 10000, (-2.0, -2.0))
        self.profile = ValidatedGeometry(AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02),
                                         0.10, 0.10, 0.8, 0.8, FEEDBACK_PROFILE)
        self.forward = AxleEnvelope(-0.24, 0.65, -0.50, 0.50, 0.0)
        turn = AxleEnvelope(-0.55, 0.55, -0.55, 0.55, 0.0)
        self.turns = {-1: turn, 1: turn}

    def mark(self, x, y, value=100):
        i, j = self.grid.cell(x, y)
        self.grid.data[j * self.grid.width + i] = value

    def plan(self, initial, goal, **options):
        return DirectionalPlanner(self.grid, self.profile, self.forward, self.turns,
                                  budget_s=2.0).plan(initial, goal, **options)

    def test_recorded_corner_returns_force_a_different_departure_after_reverse(self):
        # Axle-relative returns at 1796717066.966 and the repeated entries.
        for x, y in ((0.6363, -0.4973), (0.6466, -0.4967), (0.6483, -0.4894)):
            self.mark(x, y)
        initial, reason = self.plan((0., 0., 0.), (1.15, 0.08, 0.0))
        self.assertEqual((initial, reason), ([], "no_directional_route"))
        for heading in (0.0, 0.30, -0.40):
            with self.subTest(heading=heading):
                path, reason = self.plan((-0.15, 0., heading), (1.15, 0.08, 0.0),
                                         blocked_departures=[(0.0, 0.0, 0.0)])
                self.assertEqual(reason, "clear")
                self.assertGreater(max(y for _, y, _ in path), 0.15)

    def test_narrow_corridor_does_not_require_a_circular_turn_clearance(self):
        for col in range(self.grid.width):
            for y in (-0.62, 0.62):
                self.mark(self.grid.point(col, 0)[0], y)
        route, reason = self.plan((-0.4, 0., 0.03), (1.10, 0., 0.))
        self.assertEqual(reason, "clear")
        self.assertLess(max(abs(y) for _, y, _ in route), 0.06)
        # Actual replanning pose from the closed-loop corridor run. A small
        # rolling correction fits, even when a separate spin cannot fit.
        route, reason = self.plan((-0.2285, 0.0067, 0.0806), (1.15, 0., 0.))
        self.assertEqual(reason, "clear")
        self.assertLess(max(abs(y) for _, y, _ in route), 0.06)

    def test_live_pose_can_rejoin_grid_along_a_checked_arc(self):
        # Cells from the rejected replan in the scan-built room. Snapping
        # the axle before checking the initial heading blocked both bins.
        for x, y in ((0.625, -0.675), (0.675, -0.675), (0.625, -0.625), (0.675, -0.625),
                     (0.625, -0.575), (0.675, -0.575), (0.725, -0.575), (0.775, -0.575),
                     (0.675, -0.525), (0.725, -0.525), (0.775, -0.525)):
            self.mark(x, y)
        pose = (0.075189, 0.00289, 0.065565)
        route, reason = self.plan(pose, (1.38, -0.02, 0.0))
        self.assertEqual(reason, "clear")
        self.assertEqual(route[0], pose)
        self.assertGreater(route[1][0], pose[0])
        self.assertGreater(route[1][1], pose[1])

    def test_unknown_body_volume_and_trapped_departures_are_rejected(self):
        for k in range(100):
            for j in range(100):
                self.grid.data[j * 100 + k] = -1
        self.assertEqual(self.plan((0., 0., 0.), (1., 0., 0.)), ([], "no_directional_route"))
        self.grid.data[:] = [0] * 10000
        for i in range(64):
            angle = math.tau * i / 64
            self.mark(0.40 * math.cos(angle), 0.40 * math.sin(angle))
        self.assertEqual(self.plan((0., 0., 0.), (1., 0., 0.)), ([], "no_directional_route"))
