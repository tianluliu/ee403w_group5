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

    def test_revoking_an_unused_preparation_preserves_operator_hold(self):
        base = SimpleNamespace(_operator_hold=True, _invalidate_authorization=Mock(),
                               _session=SimpleNamespace(inhibit=Mock(return_value=True)))
        result = PhysicalBase._revoke_autonomous(base, Trigger.Request(), Trigger.Response())
        self.assertTrue(result.success)
        self.assertTrue(base._operator_hold)
        base._session.inhibit.assert_called_once()
        base._invalidate_authorization.assert_called_once()

    def test_latched_base_fault_blocks_even_manual_preparation(self):
        base = SimpleNamespace(_fault="serial write: Write timeout", _operator_hold=False,
                               _session=SimpleNamespace(prepare=Mock()), _invalidate_authorization=Mock())
        response = Trigger.Response()
        self.assertFalse(PhysicalBase._prepare(base, Trigger.Request(), response).success)
        self.assertTrue(base._operator_hold)
        base._session.prepare.assert_not_called()
