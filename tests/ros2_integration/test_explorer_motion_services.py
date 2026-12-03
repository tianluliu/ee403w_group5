"""Check service opt-in and the physical base hold with Jazzy node classes."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

try:
    import rclpy
    from std_srvs.srv import Trigger
    from robot_base_bridge.physical_base_node import PhysicalBase
    from robot_explorer.explorer_node import ExplorerNode
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


@unittest.skipUnless(HAVE_ROS, "Requires Jazzy and built base and explorer packages")
class ExplorerMotionServiceTests(unittest.TestCase):
    def test_unconfigured_autonomous_explorer_creates_no_physical_clients(self):
        rclpy.init(args=["--ros-args", "-p", "autonomous:=true"])
        self.addCleanup(rclpy.try_shutdown)
        with patch.object(ExplorerNode, "create_client") as create_client:
            explorer = ExplorerNode()
        self.addCleanup(explorer.destroy_node)
        create_client.assert_not_called()
        self.assertIsNone(explorer._prepare_client)
        self.assertIsNone(explorer._stop_client)

    def test_autonomous_prepare_cannot_override_operator_hold(self):
        base = SimpleNamespace(_operator_hold=True, _prepare=Mock())
        result = PhysicalBase._prepare_autonomous(base, Trigger.Request(), Trigger.Response())
        self.assertFalse(result.success)
        base._prepare.assert_not_called()
