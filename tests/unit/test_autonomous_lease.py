"""Exercise the physical drive callbacks with a clock-controlled Uno mock."""

import ast
import math
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from _bootstrap import REPO_ROOT
from lidar_robot import protocol
from lidar_robot.autonomous_lease import AutonomousLease
from lidar_robot.bridge import BridgeError, EncoderTimeout
from lidar_robot.kinematics import Twist, WheelSpeeds
import test_physical_base


class AutonomousDriveTests(unittest.TestCase):
    def setUp(self):
        test_physical_base.SessionTests.setUp(self)
        path = REPO_ROOT / "ros2_ws/src/robot_base_bridge/robot_base_bridge/physical_base_node.py"
        source = ast.parse(path.read_text())
        cls = next(n for n in source.body if isinstance(n, ast.ClassDef))
        methods = {"_on_command", "_drive_tick", "_expire_autonomous_lease", "_current_command", "_clear_commands", "_invalidate_authorization",
                   "_on_keepalive", "_lease_valid", "_stop", "_revoke_autonomous", "_prepare", "_prepare_autonomous",
                   "_poll", "_hold_for_encoder_timeout", "_latch_fault", "_send_feedback_drive"}
        cls.body = [item for item in cls.body if (isinstance(item, ast.FunctionDef) and item.name in methods)
                    or (isinstance(item, ast.Assign) and item.targets[0].id == "ENCODER_RECOVERY_MS")]
        cls.bases = []
        env = dict(Twist=Twist, WheelSpeeds=WheelSpeeds, String=SimpleNamespace, protocol=protocol, BridgeError=BridgeError, EncoderTimeout=EncoderTimeout, math=math)
        exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), "exec"), env)
        self.base = env["PhysicalBase"]()
        base = self.base
        base._bridge_clock = self.clock
        base._bridge = self.bridge
        base._lease = AutonomousLease()
        base._session = self.session
        base._cfg = SimpleNamespace(limits=SimpleNamespace(cmd_ttl_ms=250, cmd_period_ms=100))
        base._fault = None
        base._encoder_hold_since_ms = None
        base._encoder_timeouts = 0
        base._last_encoder_poll_ms = None
        base._max_encoder_poll_gap_ms = 0
        base._max_encoder_request_ms = 0
        base._last_odom_ms = None
        base._motion = True
        base._odometry = None
        base._operator_hold = False
        base._fault_pub = Mock()
        base.get_logger = Mock()
        base._next_drive_ms = 0
        base.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
            nanoseconds=1_000_000_000 + 1_000_000 * self.clock.now_ms(), to_msg=lambda: "stamp"))
        self.token = self.base._prepare_autonomous(None, SimpleNamespace()).message

    def heartbeat(self, token=None):
        self.base._on_keepalive(SimpleNamespace(data=token if token is not None else self.token))

    def command(self, twist):
        self.base._last_command = (twist, self.base.get_clock().now().nanoseconds,
                                   self.clock.now_ms())
        self.base._poll()

    def arm_count(self):
        return sum(protocol.decode(frame).cmd == "ARM" for frame in self.link.write_log)

    def test_pause_and_nav2_recovery_use_the_same_arm_without_replaying_drive(self):
        self.command(self.move)
        self.assertEqual(self.arm_count(), 0)  # preparation alone is insufficient
        self.heartbeat()
        self.command(self.move)
        self.assertGreater(self.mcu.outputs[0], 0)
        self.assertEqual(self.arm_count(), 1)
        self.command(Twist())
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertTrue(self.session.active)
        self.clock.advance(100)
        self.command(self.move)
        self.assertGreater(self.mcu.outputs[0], 0)
        self.clock.advance(250)
        self.base._poll()
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertTrue(self.base._zero_due_to_stale_cmd)
        self.assertTrue(self.session.active)

        for _ in range(15):  # a seconds-long internal Nav2 Wait
            self.clock.advance(100)
            self.heartbeat()
            self.base._poll()
            self.assertEqual(self.mcu.outputs, (0, 0))
            self.assertEqual(self.mcu.state, protocol.STATE_ARMED)

        self.clock.advance(100)
        self.command(Twist(0, 0.3))  # Spin sends opposing wheel speeds
        self.assertLess(self.mcu.outputs[0], 0)
        self.assertLess(self.mcu.outputs[1], 0)  # mock configuration reverses right raw polarity
        self.clock.advance(100)
        self.command(Twist(-0.04, 0))  # BackUp
        self.assertLess(self.mcu.outputs[0], 0)
        self.assertGreater(self.mcu.outputs[1], 0)
        self.assertEqual(self.arm_count(), 1)

    def test_command_expiring_during_arm_can_only_send_zero(self):
        self.heartbeat()
        original_arm = self.bridge.arm

        def slow_arm():
            original_arm()
            self.clock.advance(250)

        self.bridge.arm = slow_arm
        self.command(self.move)
        drive = protocol.decode(self.link.write_log[-1])
        self.assertEqual(drive.cmd, "DRV")
        self.assertEqual(drive.fields[1:3], ("0", "0"))
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertTrue(self.session.active)

    def test_invalid_command_revokes_even_with_live_lease(self):
        self.heartbeat()
        self.command(self.move)
        self.clock.advance(10)
        now_ns = self.base.get_clock().now().nanoseconds
        sec, nanosec = divmod(now_ns, 1_000_000_000)
        axes = SimpleNamespace(x=float("nan"), y=0.0, z=0.0)
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec), frame_id="base_link"),
            twist=SimpleNamespace(linear=axes, angular=SimpleNamespace(x=0.0, y=0.0, z=0.0)),
        )
        self.base._on_command(message)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.base._session_revoke_reason, "invalid_cmd_vel")
        self.heartbeat()
        self.command(self.move)
        self.assertEqual(self.arm_count(), 1)

    def test_missing_heartbeat_expires_even_with_new_drive_and_late_token(self):
        self.heartbeat()
        self.command(self.move)
        for _ in range(20):
            self.clock.advance(100)
            self.command(self.move)  # only the goal owner disappears
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertEqual(self.base._session_revoke_reason, "autonomous_lease_expired")
        self.heartbeat()
        self.command(self.move)
        self.assertEqual(self.arm_count(), 1)

    def test_stop_invalidates_lease_and_cannot_be_undone_by_heartbeat(self):
        self.heartbeat()
        self.command(self.move)
        result = self.base._stop(None, SimpleNamespace())
        self.assertTrue(result.success)
        self.heartbeat()
        self.command(self.move)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertEqual(self.base._session_revoke_reason, "operator_stop")
        self.assertTrue(self.base._revoke_autonomous(None, SimpleNamespace()).success)
        self.assertEqual(self.base._session_revoke_reason, "operator_stop")
        self.assertEqual(self.arm_count(), 1)

    def test_unexpected_disarm_is_a_hard_fault_even_with_live_lease(self):
        self.heartbeat()
        self.command(self.move)
        self.bridge.disarm()
        self.base._poll()
        self.base._fault_pub.publish.assert_called_once()
        self.assertIn("unexpectedly DISARMED", self.base._fault)
        self.assertTrue(self.base._operator_hold)
        self.assertFalse(self.base._lease_valid())

    def test_isolated_encoder_timeout_stops_and_discards_velocity_before_resume(self):
        self.base._odometry = Mock()
        self.base._publish_odom = Mock()
        self.heartbeat()
        self.command(self.move)
        self.link.drop_replies = 1
        self.base._poll()
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertTrue(self.session.active)
        self.assertTrue(self.base._lease_valid())
        self.assertEqual(self.base._encoder_request_ms, 50)
        self.assertEqual(self.base._publish_odom.call_count, 2)
        self.assertIsNone(self.base._encoder_hold_since_ms)
        self.assertIsNone(self.base._last_command)
        self.base._fault_pub.publish.assert_not_called()
        self.assertEqual([protocol.decode(frame).cmd for frame in self.link.write_log[-3:]],
                         ["ENC", "STOP", "ENC"])

        self.clock.advance(100)
        self.command(self.move)
        self.assertGreater(self.mcu.outputs[0], 0)
        self.assertEqual(self.arm_count(), 1)

    def test_late_encoder_sample_stops_feedback_and_drops_cached_command(self):
        self.base._wheel_feedback = Mock(operating_command=lambda twist: twist)
        self.base._odometry = Mock()
        self.base._publish_odom = Mock()
        self.heartbeat()
        self.command(self.move)
        self.assertGreater(self.mcu.outputs[0], 0)

        self.clock.advance(150)
        self.heartbeat()
        self.base._poll()
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertEqual([protocol.decode(frame).cmd for frame in self.link.write_log[-2:]],
                         ["ENC", "STOP"])
        self.assertIsNone(self.base._last_command)
        self.base._wheel_feedback.reset.assert_called_once()
        self.assertTrue(self.session.active)
        self.assertIsNone(self.base._fault)

    def test_feedback_drive_rejects_missing_and_stale_samples_before_duty(self):
        self.base._wheel_feedback = Mock(operating_command=lambda twist: twist)
        self.clock.advance(150)
        for last_sample in (None, 0):
            self.base._last_odom_ms = last_sample
            with self.assertRaisesRegex(BridgeError, "stale"):
                self.base._send_feedback_drive(self.move)
        self.base._wheel_feedback.compute.assert_not_called()

    def test_immediate_retry_uses_remaining_budget_after_delayed_stop(self):
        self.heartbeat()
        self.command(self.move)
        write = self.link.write

        def delay_stop(packet):
            if protocol.decode(packet).cmd == "STOP":
                self.clock.advance(80)
            write(packet)

        self.link.write = delay_stop
        self.link.drop_replies = 1
        started = self.clock.now_ms()
        self.base._poll()
        elapsed = self.clock.now_ms() - started
        self.assertEqual(elapsed, 130)
        self.assertGreaterEqual(elapsed + 33, self.base.ENCODER_RECOVERY_MS)
        self.assertIsNone(self.base._fault)
        self.assertIsNone(self.base._last_command)
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertTrue(self.session.active)
        self.assertEqual([protocol.decode(frame).cmd for frame in self.link.write_log[-3:]],
                         ["ENC", "STOP", "ENC"])

    def test_second_encoder_timeout_hard_latches(self):
        self.heartbeat()
        self.command(self.move)
        write = self.link.write
        def drop_only_encoder(packet):
            if protocol.decode(packet).cmd == "ENC":
                self.link.drop_replies = 1
            write(packet)
        self.link.write = drop_only_encoder
        self.base._poll()
        self.assertIn("consecutive ENC", self.base._fault)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.base._fault_pub.publish.assert_called_once()
        self.heartbeat()
        self.command(self.move)
        self.assertEqual(self.arm_count(), 1)

    def test_recovery_deadline_latches_even_if_late_encoder_reply_is_valid(self):
        self.heartbeat()
        self.command(self.move)
        self.link.drop_replies = 1
        read = self.link.read
        def late_retry_reply():
            if [protocol.decode(frame).cmd for frame in self.link.write_log[-2:]] == ["STOP", "ENC"]:
                self.clock.advance(100)
            return read()
        self.link.read = late_retry_reply
        self.base._poll()
        self.assertIn("ENC recovery exceeded", self.base._fault)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)

    def test_corrupt_encoder_reply_is_an_immediate_hard_fault(self):
        self.heartbeat()
        self.command(self.move)
        self.link.corrupt_replies = 1
        self.base._poll()
        self.assertIn("corrupt serial data during ENC", self.base._fault)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.base._encoder_timeouts, 0)

    def test_unconfirmed_hold_stop_does_not_allow_resume(self):
        self.heartbeat()
        self.command(self.move)
        self.link.drop_replies = 2  # ENC and the single hold STOP.
        self.base._poll()
        self.assertIn("encoder hold STOP not confirmed", self.base._fault)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.mcu.outputs, (0, 0))

    def test_old_token_never_renews_expired_or_replaced_lease(self):
        self.clock.advance(2000)
        self.heartbeat()
        self.assertFalse(self.base._lease_valid())
        self.assertFalse(self.base._prepare_autonomous(None, SimpleNamespace()).success)
        self.assertTrue(self.base._prepare(None, SimpleNamespace()).success)  # deliberate operator reset
        new_token = self.base._prepare_autonomous(None, SimpleNamespace()).message
        self.heartbeat()
        self.assertFalse(self.base._lease_valid())
        self.heartbeat(new_token)
        self.assertTrue(self.base._lease_valid())
