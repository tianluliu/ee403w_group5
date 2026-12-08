"""Exercise the physical ROS node with an in-memory Uno."""

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))

try:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rclpy.clock import ROSClock
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage
    from robot_base_bridge.physical_base_node import PhysicalBase
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False

from lidar_robot import protocol
from lidar_robot.clock import FakeClock, SystemClock
from lidar_robot.mock_mcu import MockMotorController
from lidar_robot.transport import LoopbackTransport


@unittest.skipUnless(HAVE_ROS, "Requires ROS 2 Jazzy and built robot_base_bridge")
class PhysicalBaseWiringTests(unittest.TestCase):
    def test_encoder_odom_tf_and_stop_share_the_same_motor_disabled_owner(self):
        config = ROOT / "config/robot.toml"
        rclpy.init(args=["--ros-args", "-p", f"config_path:={config}"])
        self.addCleanup(rclpy.try_shutdown)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)

        mcu = MockMotorController(SystemClock(), caps=3)
        link = LoopbackTransport(mcu)
        serial_path = "robot_base_bridge.physical_base_node.SerialTransport"
        with patch(serial_path, return_value=link):
            base = PhysicalBase()
        self.addCleanup(base.destroy_node)
        self.addCleanup(base.shutdown_link)
        self.assertIsInstance(base.get_clock(), ROSClock)
        client = Node("physical_base_test_client")
        self.addCleanup(client.destroy_node)
        executor.add_node(base)
        executor.add_node(client)
        data, odom, transforms = [], [], []
        client.create_subscription(String, "/physical/encoders",
                                   lambda msg: data.append(json.loads(msg.data)), 10)
        client.create_subscription(Odometry, "/odom", odom.append, 10)
        client.create_subscription(TFMessage, "/tf", lambda msg: transforms.extend(msg.transforms), 10)
        service = client.create_client(Trigger, "/physical_base/stop")
        self.assertTrue(service.wait_for_service(timeout_sec=5.0))
        future = service.call_async(Trigger.Request())
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not (data and len(odom) >= 4 and len(transforms) >= 4 and future.done()):
            executor.spin_once(timeout_sec=0.1)
        self.assertTrue(data and odom and transforms and future.done())
        self.assertFalse(data[-1]["motion_enabled"])
        self.assertEqual(data[-1]["encoder_snapshot"]["state"], "DISARMED")
        self.assertEqual((odom[-1].header.frame_id, odom[-1].child_frame_id), ("odom", "base_link"))
        self.assertTrue(any(t.header.frame_id == "odom" and t.child_frame_id == "base_link"
                            for t in transforms))
        tf = [t for t in transforms if t.header.frame_id == "odom" and t.child_frame_id == "base_link"]
        self.assertGreaterEqual(len(odom), 4)
        self.assertGreaterEqual(len(tf), 4)
        for messages in (odom, tf):
            stamps = [(msg.header.stamp.sec, msg.header.stamp.nanosec) for msg in messages]
            self.assertTrue(all(a < b for a, b in zip(stamps, stamps[1:])))
        self.assertTrue(all(msg.pose.pose.position.x == 0 and msg.pose.pose.position.y == 0
                            and msg.pose.pose.orientation.w == 1 for msg in odom))
        self.assertTrue(future.result().success)
        self.assertFalse({"ARM", "DRV"} & {protocol.decode(frame).cmd for frame in link.write_log})

    def test_zero_and_resume_then_operator_stop_and_invalid_command(self):
        self.exercise_motion_session("0", "open-loop")

    def test_feedback_commands_follow_the_same_stop_and_recovery_path(self):
        self.exercise_motion_session("1", "wheel-feedback-v5")

    def powered_base(self, feedback):
        with tempfile.TemporaryDirectory() as temp:
            config = Path(temp) / "robot.toml"
            source = (ROOT / "config/robot.toml").read_text()
            config.write_text(source.replace("motors_enabled = false", "motors_enabled = true"))
            rclpy.init(args=["--ros-args", "-p", f"config_path:={config}", "-p", "enable_motion:=true"])
            self.addCleanup(rclpy.try_shutdown)
            clock = FakeClock()
            mcu = MockMotorController(clock, caps=3)
            link = LoopbackTransport(mcu)
            with (patch("robot_base_bridge.physical_base_node.SerialTransport", return_value=link),
                  patch("robot_base_bridge.physical_base_node.SystemClock", return_value=clock),
                  patch.dict("os.environ", {"EE403W_WHEEL_FEEDBACK": feedback})):
                base = PhysicalBase()
        self.addCleanup(base.destroy_node)
        self.addCleanup(base.shutdown_link)
        return base, mcu, link, clock

    def test_feedback_honors_final_zero_during_rotation_ramps(self):
        base, mcu, _, clock = self.powered_base("1")

        def publish(linear, yaw, *, before_monitor=None):
            msg = TwistStamped()
            msg.header.stamp = base.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = linear
            msg.twist.angular.z = before_monitor if before_monitor is not None else yaw
            base._on_governed_command(msg)
            msg.twist.angular.z = yaw
            base._on_command(msg)
            clock.advance(33)
            base._poll()

        for entry, target, initial, assisted in (
                ((0, -0.05), (0, -0.08), (27, -29), (104, -104)),
                ((0, 0.05), (0, 0.08), (-29, 28), (-60, 60))):
            with self.subTest(target=target):
                self.assertTrue(base._prepare(Trigger.Request(), Trigger.Response()).success)
                publish(*entry)
                self.assertEqual(mcu.outputs, initial)
                for _ in range(4):
                    publish(*target)
                self.assertEqual(mcu.outputs, assisted)
                publish(0.01, target[1])
                self.assertEqual(mcu.outputs, (0, 0))
                for _ in range(4):
                    publish(*target)
                self.assertNotEqual(mcu.outputs, assisted)
                publish(0, 0)
                self.assertEqual(mcu.outputs, (0, 0))
                self.assertTrue(base._stop(Trigger.Request(), Trigger.Response()).success)
                self.assertEqual(mcu.state, protocol.STATE_DISARMED)

        for sign in (-1, 1):
            self.assertTrue(base._prepare(Trigger.Request(), Trigger.Response()).success)
            publish(0, sign * 0.08, before_monitor=sign * 0.4)
            self.assertLess(max(map(abs, mcu.outputs)), 60)
            publish(0, 0)
            self.assertEqual(mcu.outputs, (0, 0))
            self.assertTrue(base._stop(Trigger.Request(), Trigger.Response()).success)

    def exercise_motion_session(self, feedback, expected_control):
        base, mcu, link, clock = self.powered_base(feedback)
        self.assertEqual(base._drive_control_name(), expected_control)

        def command(speed):
            msg = TwistStamped()
            msg.header.stamp = base.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = speed
            base._on_command(msg)
            clock.advance(33)
            base._poll()

        def arm_count():
            return sum(protocol.decode(frame).cmd == "ARM" for frame in link.write_log)

        self.assertTrue(base._prepare(Trigger.Request(), Trigger.Response()).success)
        clock.advance(33)
        base._poll()  # Idle after preparation, before the first message.
        self.assertTrue(base._session.ready)
        if feedback == "1":
            command(0.01)
            self.assertTrue(base._session.ready)
            self.assertEqual(arm_count(), 0)
        command(0.05)
        self.assertEqual(arm_count(), 1)
        self.assertGreater(mcu.outputs[0], 0)

        if feedback == "1":
            # The normal 20% forward slowdown must stop immediately and
            # remain a non-fault hold so recovery can use the same session.
            command(0.05 * 0.20)
            self.assertEqual(mcu.outputs, (0, 0))
            for _ in range(24):
                command(0.05 * 0.20)
            self.assertIsNone(base._fault)
            self.assertTrue(base._session.active)
            base._next_drive_ms = 0
            command(-0.025 * 0.80)
            self.assertTrue(all(duty < 0 for duty in mcu.outputs))

        link.drop_replies = 1
        command(0.05)
        self.assertEqual([protocol.decode(frame).cmd for frame in link.write_log[-3:]],
                         ["ENC", "STOP", "ENC"])
        self.assertEqual(mcu.outputs, (0, 0))
        self.assertIsNone(base._last_command)
        self.assertIsNone(base._fault)
        self.assertEqual(arm_count(), 1)

        command(0.0)  # Brakes even before the next periodic drive refresh.
        self.assertEqual(mcu.outputs, (0, 0))
        self.assertTrue(base._session.active)
        self.assertEqual(mcu.state, protocol.STATE_ARMED)
        base._next_drive_ms = 0
        command(0.05)
        self.assertEqual(arm_count(), 1)
        self.assertGreater(mcu.outputs[0], 0)

        self.assertTrue(base._stop(Trigger.Request(), Trigger.Response()).success)
        self.assertTrue(base._operator_hold)
        self.assertFalse(base._prepare_autonomous(Trigger.Request(), Trigger.Response()).success)
        command(0.05)
        self.assertEqual(arm_count(), 1)
        self.assertEqual(mcu.state, protocol.STATE_DISARMED)

        self.assertTrue(base._prepare(Trigger.Request(), Trigger.Response()).success)
        command(0.05)
        self.assertEqual(arm_count(), 2)
        command(float("nan"))
        command(0.05)
        self.assertEqual(arm_count(), 2)
        self.assertEqual(mcu.outputs, (0, 0))
        self.assertEqual(mcu.state, protocol.STATE_DISARMED)
