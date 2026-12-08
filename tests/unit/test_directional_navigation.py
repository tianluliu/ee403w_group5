"""Departure feasibility regressions for the physical v5 envelope."""

import json
import math
import time
import unittest

from _bootstrap import REPO_ROOT
from lidar_robot.directional_navigation import (
    HEADINGS, DirectionalPlanner, Grid, _collision_rows, _kernel, scan_clear_for_spin,
)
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
        # Geometry assertions need enough time to exhaust the graph on the Pi.
        # The standalone replay benchmark enforces the production deadline.
        return DirectionalPlanner(self.grid, self.profile, self.forward, self.turns,
                                  budget_s=15.0).plan(initial, goal, **options)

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

    def test_recorded_startup_needs_both_scan_certified_spin_and_reachable_viewpoint(self):
        fixture = json.loads((REPO_ROOT / "tests/fixtures/directional_startup.json").read_text())
        recorded_grid = fixture["global_grid"]
        cells = [value for value, count in recorded_grid.pop("rows_rle") for _ in range(count)]
        self.grid = Grid(data=cells, **recorded_grid)
        scan = fixture["scan"]
        ranges = [math.inf if r is None else r for r in scan["ranges"]]
        parameters = dict(increment=scan["angle_increment"], minimum=scan["range_min"], maximum=scan["range_max"],
                          laser_offset=0.0, radius=self.turns[1].clearance_radius + self.profile.envelope.margin)
        self.assertTrue(scan_clear_for_spin(ranges, **parameters))
        too_close = list(ranges)
        too_close[200] = 0.76
        self.assertFalse(scan_clear_for_spin(too_close, **parameters))
        blind = list(ranges)
        blind[100:114] = [math.inf] * 14
        self.assertFalse(scan_clear_for_spin(blind, **parameters))

        for goal in fixture["goals"]:
            start = tuple(fixture["start"])
            self.assertEqual(self.plan(start, goal), ([], "no_directional_route"))
            self.assertEqual(self.plan(start, goal, verified_spin=True), ([], "no_directional_route"))
            path, reason = self.plan(start, goal, verified_spin=True, frontier_viewpoint=True)
            self.assertEqual(reason, "clear")
            viewpoint = path[-1]
            self.assertLessEqual(math.dist(viewpoint[:2], goal[:2]), 0.26)
            self.assertGreater(math.dist(viewpoint[:2], start[:2]), 0.25)
            self.assertEqual(self.plan(start, viewpoint, verified_spin=True)[1], "clear")

        self.grid.data[:] = [-1] * len(cells)
        self.assertEqual(self.plan(start, fixture["goals"][0], verified_spin=True, frontier_viewpoint=True),
                         ([], "no_directional_route"))


    def test_swept_spans_match_cellwise_envelope_and_raster(self):
        resolution = 0.05000000074505806
        for heading, _, _ in HEADINGS:
            for envelope, length, turn in (
                    (self.forward, 0.11, 0.0), (self.turns[1], 0.0, -0.46),
                    (self.profile.envelope, 0.0, 1.06)):
                pad = resolution / math.sqrt(2) + resolution / 4
                radius = envelope.clearance_radius + abs(length) + pad
                reach = math.ceil(radius / resolution)
                end = heading + turn
                turn = end - heading
                steps = max(1, math.ceil((abs(turn) * radius + abs(length)) * 2 / resolution))
                expected = set()
                for step in range(steps + 1):
                    portion = step / steps
                    angle = heading + turn * portion
                    c, s = math.cos(angle), math.sin(angle)
                    dx = length * portion * math.cos(heading)
                    dy = length * portion * math.sin(heading)
                    for j in range(-reach, reach + 1):
                        for i in range(-reach, reach + 1):
                            x, y = i * resolution - dx, j * resolution - dy
                            if envelope.contains(c * x + s * y, -s * x + c * y, extra=pad):
                                expected.add((i, j))
                spans = _kernel(envelope, heading, resolution, length, end)
                self.assertEqual({(i, j) for j, left, right in spans for i in range(left, right + 1)},
                                 expected)

        source = (0, 0, 1 << 11, 0, 0, 0)
        width = 32
        for outside in (False, True):
            mask = _collision_rows(source, width, outside, spans)
            for j, row in enumerate(mask):
                for i in range(width):
                    blocked = any(
                        bool(source[j + dy] & (1 << (i + dx)))
                        if 0 <= i + dx < width and 0 <= j + dy < len(source) else outside
                        for dx, dy in expected
                    )
                    self.assertEqual(bool(row & (1 << i)), blocked)
            self.assertIs(mask, _collision_rows(source, width, outside, spans))
            changed = (0,) * len(source)
            if not outside:
                self.assertNotEqual(mask, _collision_rows(changed, width, outside, spans))

    def test_expired_production_budget_is_a_timeout_not_geometric_rejection(self):
        path, reason = self.plan((0., 0., 0.), (1., 0., 0.), deadline=time.monotonic() - 0.01)
        self.assertEqual((path, reason), ([], "search_deadline"))


    def test_fixed_warmup_fills_lattice_kernels_without_building_map_masks(self):
        planner = DirectionalPlanner(self.grid, self.profile, self.forward, self.turns)
        planner.warm_lattice()
        misses = _kernel.cache_info().misses
        self.assertEqual(planner._moves, {})
        self.assertEqual(planner._rotations, {})
        fresh_map = DirectionalPlanner(self.grid, self.profile, self.forward, self.turns)
        for h in range(len(HEADINGS)):
            fresh_map._move_mask(h)
            fresh_map._rotate_mask(h, -1)
            fresh_map._rotate_mask(h, 1)
        self.assertEqual(_kernel.cache_info().misses, misses)
