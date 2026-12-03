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
        self.assertIn("desired_linear_vel: 0.08", physical["controller_server"])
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
        self.assertIn("max_velocity:\n    - 0.08\n    - 0.0\n    - 0.4",
                      physical["velocity_smoother"])

    def test_physical_zones_enclose_the_padded_footprint_and_preserve_approach(self):
        collision = self.sections(self.physical)["collision_monitor"]
        zones = dict(re.findall(r"(?ms)^    (HardStop|SlowZone|FootprintApproach):\n"
                                r"(.*?)(?=^    \S|\Z)", collision))

        def points(name):
            return json.loads(re.search(r'^      points: "(.*)"$', zones[name], re.MULTILINE)[1])

        self.assertIn("polygons:\n    - HardStop\n    - SlowZone\n    - FootprintApproach", collision)
        hard = points("HardStop")
        slow = points("SlowZone")
        self.assertEqual(hard, [[0.28, 0.28], [0.28, -0.28], [-0.28, -0.28], [-0.28, 0.28]])
        self.assertEqual(slow, [[0.40, 0.36], [0.40, -0.36], [-0.36, -0.36], [-0.36, 0.36]])
        body = tomllib.loads((REPO_ROOT / "config/robot.toml").read_text())["body"]
        for axis in (0, 1):
            coords = [point[axis] for point in body["footprint"]]
            self.assertGreaterEqual(max(point[axis] for point in hard) - max(coords),
                                    body["footprint_padding_m"] + 0.05)
            self.assertGreaterEqual(min(coords) - min(point[axis] for point in hard),
                                    body["footprint_padding_m"] + 0.05)
        for name, action, topic in (("HardStop", "stop", "physical_hard_stop"),
                                    ("SlowZone", "slowdown", "physical_slow_zone")):
            for value in (f"action_type: {action}", "min_points: 2", "visualize: true",
                          "enabled: true", f"polygon_pub_topic: {topic}"):
                self.assertIn(value, zones[name])
        self.assertIn("slowdown_ratio: 0.35", zones["SlowZone"])
        for value in ("action_type: approach", "time_before_collision: 2.0",
                      "simulation_time_step: 0.05", "min_points: 3", "enabled: true",
                      "footprint_topic: /local_costmap/published_footprint"):
            self.assertIn(value, zones["FootprintApproach"])
        self.assertNotIn("HardStop", self.sim)
        self.assertNotIn("SlowZone", self.sim)
