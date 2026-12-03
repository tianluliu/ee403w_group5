import unittest

from lidar_robot.recovery_geometry import AxleEnvelope, EscapeChoice, choose_escape


class PhysicalEscapeGeometryTests(unittest.TestCase):
    # Synthetic axle-referenced fixtures only. Neither set describes the rover.
    narrow = AxleEnvelope(-0.08, 0.32, -0.18, 0.20, 0.02)
    wide = AxleEnvelope(-0.20, 0.32, -0.36, 0.36, 0.02)

    @staticmethod
    def choose(envelope, points, **kwargs):
        return choose_escape(envelope, points, stopping_distance=0.02, stopping_angle=0.04,
                             fresh=kwargs.pop("fresh", True), **kwargs)

    def test_rear_wall_allows_only_shorter_retreat_with_synthetic_narrow_body(self):
        result, _ = self.choose(self.narrow, [(-0.2422, 0.0042)])
        self.assertEqual(result, EscapeChoice("reverse", 0.10))

    def test_latest_wall_blocks_reverse_with_synthetic_deeper_rear(self):
        self.assertFalse(self.wide.reverse_clear([(-0.2422, 0.0042)], 0.05, 0.02))

    def test_previous_rear_right_scene_depends_on_actual_lateral_envelope(self):
        points = [(-0.25, -0.36), (-0.22, -0.355)]
        self.assertEqual(self.choose(self.narrow, points)[0], EscapeChoice("reverse", 0.15))
        self.assertIsNone(self.choose(self.wide, points)[0])

    def test_asymmetric_front_corner_sweep_checks_signed_rotation(self):
        for side, clear_kind in ((1, "right"), (-1, "left")):
            with self.subTest(side=side):
                points = [(-0.13, 0), (0.30, side * 0.26)]
                result, _ = self.choose(self.narrow, points)
                self.assertEqual(result.kind, clear_kind)

    def test_sensor_staleness_and_empty_points_refuse_all_maneuvers(self):
        for points, fresh in (([(1.0, 1.0)], False), ([], True)):
            choice, reason = self.choose(self.narrow, points, fresh=fresh)
            self.assertIsNone(choice)
            self.assertIn("telemetry", reason)

    def test_excludes_failed_directions_at_unchanged_scene(self):
        choice, reason = self.choose(self.narrow, [(1.0, 1.0)],
                                     rejected={"reverse", "left", "right"})
        self.assertIsNone(choice)
        self.assertIn("previously failed", reason)
