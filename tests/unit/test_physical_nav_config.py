"""Static physical Nav2 configuration checks on hosts without ROS/PyYAML."""

import json
import re
import tomllib
import unittest

from _bootstrap import REPO_ROOT


class PhysicalNavConfigTests(unittest.TestCase):
    def setUp(self):
        self.physical = (REPO_ROOT / "config/nav2_physical.yaml").read_text()
        self.sim = (REPO_ROOT / "config/nav2_sim.yaml").read_text()

    @staticmethod
    def sections(config):
        return dict(re.findall(r"(?ms)^(\w+):\n(.*?)(?=^\w+:|\Z)", config))

    def test_physical_rpp_and_planar_costmap_do_not_replace_simulation_plugins(self):
        physical = self.sections(self.physical)
        self.assertIn("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                      physical["controller_server"])
        self.assertNotIn("MPPIController", self.physical)
        self.assertIn("controller_frequency: 10.0", physical["controller_server"])
        self.assertIn("desired_linear_vel: 0.05", physical["controller_server"])
        for required in ("allow_reversing: false", "use_rotate_to_heading: true",
                         "use_collision_detection: true"):
            self.assertIn(required, physical["controller_server"])
        self.assertIn("rolling_window: true", physical["local_costmap"])
        self.assertIn("nav2_costmap_2d::ObstacleLayer", physical["local_costmap"])
        for required in ("topic: /scan", "clearing: true", "marking: true"):
            self.assertIn(required, physical["local_costmap"])
        self.assertNotIn("VoxelLayer", self.physical)
        self.assertIn("nav2_mppi_controller::MPPIController", self.sim)
        self.assertIn("nav2_costmap_2d::VoxelLayer", self.sim)

    def test_scan_age_override_preserves_final_collision_monitor_and_speed_limits(self):
        physical = self.sections(self.physical)
        collision = physical["collision_monitor"]
        for pattern in (r"^    source_timeout: 0\.75$", r"^      source_timeout: 0\.75$",
                        r"^    cmd_vel_in_topic: cmd_vel_smoothed$", r"^    cmd_vel_out_topic: cmd_vel$",
                        r"^    base_shift_correction: true$", r"^      action_type: approach$"):
            self.assertRegex(collision, "(?m)" + pattern)
        self.assertIn("    stop_pub_timeout: 2.0", collision)
        self.assertIn("max_velocity:\n    - 0.05\n    - 0.0\n    - 0.4",
                      physical["velocity_smoother"])


    def test_physical_velocity_polygons_cover_the_padded_footprint_in_each_direction(self):
        collision = self.sections(self.physical)["collision_monitor"]
        zones = dict(re.findall(r"(?ms)^    (VelocityPolygonHardStop|VelocityPolygonSlow|VelocityPolygonSlowReverse|FootprintApproach):"
                                r"\n(.*?)(?=^    \S|\Z)", collision))
        self.assertIn("polygons:\n    - VelocityPolygonHardStop\n    - VelocityPolygonSlow\n"
                      "    - VelocityPolygonSlowReverse\n    - FootprintApproach", collision)
        self.assertNotIn("max_points", self.physical)
        body = tomllib.loads((REPO_ROOT / "config/robot.toml").read_text())["body"]
        front = max(x for x, _ in body["footprint"]) + body["footprint_padding_m"]
        rear = min(x for x, _ in body["footprint"]) - body["footprint_padding_m"]
        order = ["rotate_left", "rotate_right", "forward", "backward", "stopped", "fallback"]
        expected_limits = [
            (-0.0005, 0.0005, 0.001, 0.4),
            (-0.0005, 0.0005, -0.4, -0.001),
            (0.0005, 0.05, -0.4, 0.4),
            (-0.04, -0.0005, -0.4, 0.4),
            (-0.0005, 0.0005, -0.001, 0.001),
            (-1.0, 1.0, -3.2, 3.2),
        ]
        stop_shapes = [(0.45, -0.45, 0.45), (0.45, -0.45, 0.45),
                       (0.45, -0.24, 0.40), (0.24, -0.45, 0.40),
                       (0.35, -0.35, 0.35), (0.45, -0.45, 0.45)]
        slow_shapes = [(0.55, -0.55, 0.55), (0.55, -0.55, 0.55),
                       (0.65, -0.24, 0.50), (0.0, 0.0, 0.0),
                       (0.45, -0.45, 0.45), (0.65, -0.65, 0.65)]
        for zone_name, action, topic, shapes in (
            ("VelocityPolygonHardStop", "stop", "physical_hard_stop", stop_shapes),
            ("VelocityPolygonSlow", "slowdown", "physical_slow_zone", slow_shapes),
        ):
            zone = zones[zone_name]
            for value in ("type: velocity_polygon", f"action_type: {action}", "min_points: 1",
                          "visualize: true", "enabled: true", "holonomic: false",
                          f"polygon_pub_topic: {topic}", f"velocity_polygons: [{', '.join(order)}]"):
                self.assertIn(value, zone)
            subzones = dict(re.findall(r"(?ms)^      (\w+):\n(.*?)(?=^      \S|\Z)", zone))
            limits = []
            for name, (x_max, x_min, side) in zip(order, shapes):
                with self.subTest(zone=zone_name, direction=name):
                    block = subzones[name]
                    points = json.loads(re.search(r'^        points: "(.*)"$', block, re.M)[1])
                    self.assertEqual(points,
                                     [[x_max, side], [x_max, -side], [x_min, -side], [x_min, side]])
                    if side:
                        self.assertGreaterEqual(x_max, front)
                        self.assertLessEqual(x_min, rear)
                        if name in ("forward", "backward", "rotate_left", "rotate_right"):
                            pad = body["footprint_padding_m"]
                            padded_corner_radius = max(
                                ((abs(x) + pad) ** 2 + (abs(y) + pad) ** 2) ** 0.5
                                for x, y in body["footprint"])
                            self.assertGreater(side, padded_corner_radius)
                    limits.append(tuple(float(re.search(rf"^        {key}: (\S+)$", block, re.M)[1])
                                        for key in ("linear_min", "linear_max", "theta_min", "theta_max")))
            self.assertEqual(limits, expected_limits)

            def select(v, w):
                return next((name for name, (v_min, v_max, w_min, w_max) in zip(order, limits)
                             if v_min <= v <= v_max and w_min <= w <= w_max), None)

            for v, w, name in ((0.001, 0, "forward"), (-0.001, 0, "backward"), (0, 0, "stopped"),
                               (0, 0.35, "rotate_left"), (0, -0.35, "rotate_right"),
                               (-0.0005, 0.4, "rotate_left"), (0.0005, -0.4, "rotate_right"),
                               (0.05, 0.4, "forward"), (-0.04, -0.4, "backward"),
                               (0.09, 0, "fallback")):
                self.assertEqual(select(v, w), name)
            for v in range(-40, 51):
                for w in range(-40, 41):
                    self.assertIn(select(v / 1000, w / 100), order[:-1])

        self.assertIn("slowdown_ratio: 0.20", zones["VelocityPolygonSlow"])
        reverse_zone = zones["VelocityPolygonSlowReverse"]
        for value in ("type: velocity_polygon", "action_type: slowdown", "slowdown_ratio: 0.80",
                      "min_points: 1", "polygon_pub_topic: physical_reverse_slow_zone",
                      "velocity_polygons: [rotate_left, rotate_right, backward, fallback]"):
            self.assertIn(value, reverse_zone)
        reverse_subzones = dict(re.findall(r"(?ms)^      (\w+):\n(.*?)(?=^      \S|\Z)", reverse_zone))
        reverse_limits = []
        for name in ("rotate_left", "rotate_right", "backward", "fallback"):
            block = reverse_subzones[name]
            points = json.loads(re.search(r'^        points: "(.*)"$', block, re.M)[1])
            expected = [[0.24, 0.50], [0.24, -0.50], [-0.65, -0.50], [-0.65, 0.50]]
            self.assertEqual(points, expected if name == "backward" else [[0.0, 0.0]] * 4)
            reverse_limits.append(tuple(float(re.search(rf"^        {key}: (\S+)$", block, re.M)[1])
                                        for key in ("linear_min", "linear_max", "theta_min", "theta_max")))
        self.assertEqual(reverse_limits, [expected_limits[order.index(name)] for name in
                                         ("rotate_left", "rotate_right", "backward", "fallback")])
        self.assertAlmostEqual(0.05 * float(re.search(r"slowdown_ratio: (\S+)",
                                                     zones["VelocityPolygonSlow"])[1]), 0.01)
        self.assertAlmostEqual(-0.025 * float(re.search(r"slowdown_ratio: (\S+)",
                                                       reverse_zone)[1]), -0.02)
        for value in ("action_type: approach", "time_before_collision: 2.0",
                      "simulation_time_step: 0.05", "min_points: 3", "enabled: true",
                      "footprint_topic: /local_costmap/published_footprint"):
            self.assertIn(value, zones["FootprintApproach"])
        self.assertNotIn("VelocityPolygonHardStop", self.sim)
        self.assertNotIn("VelocityPolygonSlow", self.sim)

    def test_physical_progress_checker_accepts_slow_motion_and_detects_stall(self):
        checker = self.sections(self.physical)["controller_server"]
        self.assertIn("plugin: nav2_controller::PoseProgressChecker", checker)
        radius, angle, allowance = (float(re.search(rf"{name}: (\S+)", checker)[1]) for name in
                                    ("required_movement_radius", "required_movement_angle",
                                     "movement_time_allowance"))
        self.assertEqual((radius, angle, allowance), (0.02, 0.15, 3.0))
        # Jazzy renews the baseline for displacement or yaw strictly above
        # threshold. At 10 Hz the first check beyond 3 s fails if stationary.
        self.assertGreater(0.01 * (allowance - 0.1), radius)
        self.assertGreater(0.1 * (allowance - 0.1), angle)
        self.assertFalse(0.0 > radius or 0.0 > angle)
        self.assertNotIn("required_movement_radius: 0.02", self.sim)
