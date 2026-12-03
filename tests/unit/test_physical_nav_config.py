"""Static physical Nav2 configuration checks on hosts without ROS/PyYAML."""

import re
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
