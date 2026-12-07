import math
import unittest

from lidar_robot.axle_frontiers import clear_axle_pose, evaluate_axle_frontiers, reachable_headings
from lidar_robot.exploration import GridMap, clear_frontier_start, find_frontier_clusters
from lidar_robot.recovery_geometry import AxleEnvelope


class AxleFrontierTests(unittest.TestCase):
    def test_narrow_portal_yields_forward_reachable_frontier(self):
        width, height = 80, 50
        values = tuple(
            100 if x in (0, width - 1) or y in (0, height - 1) or (x == 30 and not 19 <= y <= 31)
            else -1 if x >= 60 else 0
            for y in range(height) for x in range(width)
        )
        grid = GridMap(width, height, values)
        axle = AxleEnvelope(-0.065, 0.26, -0.2, 0.2, 0.02)
        start = (15, 25)
        self.assertFalse(find_frontier_clusters(grid, start, clearance_m=axle.clearance_radius))
        clusters, ranked = evaluate_axle_frontiers(
            grid, start, 0.0, axle, min_cluster_size=5, standoff_m=0.2,
            information_radius_m=0.5, stage=lambda _, fn, *args, **kwargs: fn(*args, **kwargs),
        )
        self.assertTrue(clusters)
        self.assertGreater(ranked[0].goal.cell[0], 30)
        self.assertIn((*ranked[0].goal.cell, round(ranked[0].goal.yaw_rad / (3.141592653589793 / 4)) % 8),
                      reachable_headings(grid, start, 0.0, axle))

    def test_unknown_barrier_is_never_traversed(self):
        grid = GridMap(60, 36, tuple(-1 if x == 30 else 0
                                     for _ in range(36) for x in range(60)))
        axle = AxleEnvelope(-0.065, 0.26, -0.2, 0.2, 0.02)
        states = reachable_headings(grid, (16, 18), 0.0, axle)
        self.assertTrue(states)
        self.assertTrue(all(x < 30 for x, _, _ in states))

    def test_rear_wall_outside_body_does_not_prevent_forward_exit(self):
        grid = GridMap(60, 36, tuple(100 if x == 7 else 0
                                     for _ in range(36) for x in range(60)))
        axle = AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02)
        start = (12, 18)
        self.assertFalse(clear_frontier_start(grid, start, axle.clearance_radius))
        self.assertTrue(clear_axle_pose(grid, start, 0.0, axle))
        self.assertFalse(clear_axle_pose(grid, start, math.pi, axle))
        self.assertIn((13, 18, 0), reachable_headings(grid, start, 0.0, axle))

    def test_farther_heading_is_used_when_nearest_sweeps_into_wall(self):
        grid = GridMap(60, 36, tuple(100 if y == 23 else 0
                                     for y in range(36) for _ in range(60)))
        axle = AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02)
        start, yaw, offset = (30, 15), math.radians(23.25), (0.0, 0.024)
        self.assertFalse(clear_axle_pose(grid, start, yaw, axle, snap_rad=math.pi / 4 - yaw,
                                        offset_m=offset, recenter=True))
        self.assertIn((31, 15, 0), reachable_headings(grid, start, yaw, axle, offset))

    def test_direct_entry_reaches_heading_beyond_blocked_lattice_edges(self):
        grid = GridMap(45, 45, tuple(
            100 if y == 29 or (x <= 16 and y == 16) else -1 if x <= 16 and y < 16 else 0
            for y in range(45) for x in range(45)
        ))
        axle = AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02)
        start, yaw, offset = (20, 20), math.radians(142.04), (-0.01264, 0.00907)
        states = reachable_headings(grid, start, yaw, axle, offset)
        self.assertIn((21, 20, 0), states)
        self.assertIn((30, 20, 0), states)
