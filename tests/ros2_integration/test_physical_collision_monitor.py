"""Verify the real Jazzy Collision Monitor with synthetic scans and no motor node."""

import math
from pathlib import Path
import subprocess
import tempfile
import time
import tomllib
import unittest
import uuid

try:
    import rclpy
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, TwistStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.msg import CollisionMonitorState
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


@unittest.skipUnless(HAVE_ROS, "Requires ROS 2 Jazzy with Nav2")
class PhysicalCollisionMonitorTests(unittest.TestCase):
    def test_sparse_obstacle_stop_slowdown_and_escape_with_physical_parameters(self):
        try:
            prefix = Path(get_package_prefix("nav2_collision_monitor"))
        except PackageNotFoundError:
            self.skipTest("nav2_collision_monitor is unavailable")
        binary = prefix / "lib/nav2_collision_monitor/collision_monitor"
        if not binary.is_file():
            self.skipTest("nav2_collision_monitor executable is unavailable")

        ns = "collision_test_" + uuid.uuid4().hex[:8]
        root = Path(__file__).resolve().parents[2]
        config = (root / "config/nav2_physical.yaml").read_text()
        monitor_params = config.split("\ncollision_monitor:\n", 1)[1]
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        params = Path(work.name) / "collision.yaml"
        params.write_text(f"/{ns}/collision_monitor:\n" + monitor_params)
        log = (Path(work.name) / "monitor.log").open("w+")
        self.addCleanup(log.close)
        proc = subprocess.Popen(
            [str(binary), "--ros-args", "--params-file", str(params), "-r", f"__ns:=/{ns}",
             "-r", f"/scan:=/{ns}/scan", "-r", f"/local_costmap/published_footprint:=/{ns}/footprint",
             "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"],
            stdout=log, stderr=subprocess.STDOUT,
        )

        def stop_process():
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

        self.addCleanup(stop_process)
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        node = Node("fixture", namespace=ns)
        self.addCleanup(node.destroy_node)

        transition = node.create_client(ChangeState, "collision_monitor/change_state")
        self.assertTrue(transition.wait_for_service(timeout_sec=8))
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            req = ChangeState.Request(transition=Transition(id=step))
            future = transition.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            log.seek(0)
            self.assertTrue(future.done() and future.result().success, log.read())

        tf_pub = node.create_publisher(
            TFMessage, "tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        identity = TransformStamped(child_frame_id="base_link")
        identity.header.frame_id = "odom"
        identity.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[identity]))

        body = tomllib.loads((root / "config/robot.toml").read_text())["body"]
        pad = body["footprint_padding_m"]
        footprint = PolygonStamped()
        # The local costmap supplies the padded polygon in odom.
        footprint.header.frame_id = "odom"
        footprint.polygon.points = [
            Point32(x=x + math.copysign(pad, x), y=y + math.copysign(pad, y))
            for x, y in body["footprint"]
        ]
        footprint_pub = node.create_publisher(PolygonStamped, "footprint", 10)
        scan_pub = node.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
        cmd_pub = node.create_publisher(TwistStamped, "cmd_vel_smoothed", 10)
        commands, states, stop_polygons = [], [], []
        node.create_subscription(TwistStamped, "cmd_vel", commands.append, 10)
        node.create_subscription(CollisionMonitorState, "collision_monitor_state", states.append, 10)

        node.create_subscription(PolygonStamped, "physical_hard_stop", stop_polygons.append, 10)

        def check_obstacle(ranges, angle, drive, turn, expected, zone=None):
            stop_polygons.clear()
            commands.clear()
            states.clear()
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                stamp = node.get_clock().now().to_msg()
                footprint.header.stamp = stamp
                footprint_pub.publish(footprint)
                scan = LaserScan(angle_min=angle, angle_max=angle + 0.02 * (len(ranges) - 1),
                                 angle_increment=0.02, range_min=0.05, range_max=12.0,
                                 ranges=ranges)
                scan.header.stamp = stamp
                scan.header.frame_id = "base_link"
                scan_pub.publish(scan)
                cmd = TwistStamped()
                cmd.header = scan.header
                cmd.twist.linear.x = drive
                cmd.twist.angular.z = turn
                cmd_pub.publish(cmd)
                until = time.monotonic() + 0.05
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=max(0.0, until - time.monotonic()))
                if len(commands) >= 2 and all(
                    math.isclose(msg.twist.linear.x, expected[0], abs_tol=1e-6)
                    and math.isclose(msg.twist.angular.z, expected[1], abs_tol=1e-6)
                    for msg in commands[-2:]
                ) and stop_polygons and (zone is None or states and states[-1].polygon_name == zone):
                    return [(point.x, point.y) for point in stop_polygons[-1].polygon.points]
            log.seek(0)
            self.fail(f"Expected {zone} with velocity {expected}, got {commands[-2:]}\n{log.read()}")

        check_obstacle([1.0], 0.0, 0.05, 0.0, (0.05, 0.0))

        stop = "VelocityPolygonHardStop"
        slow = "VelocityPolygonSlow"
        # Losing one of two returns no longer clears the stop. Losing every
        # return clears the obstacle, but does not change the selected polygon.
        forward = check_obstacle([0.39, 0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)
        self.assertEqual(forward, check_obstacle([0.39, math.inf], 0.0, 0.05, 0.0, (0.0, 0.0)))
        self.assertEqual(forward, check_obstacle([math.inf], 0.0, 0.05, 0.0, (0.05, 0.0)))
        check_obstacle([0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)

        # Keep each obstacle fixed while commanding escape in the opposite direction.
        check_obstacle([0.39], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.39], math.pi, -0.04, 0.0, (0.0, 0.0), stop)
        check_obstacle([0.39], math.pi, 0.05, 0.0, (0.05, 0.0))

        for turn in (0.35, -0.35):
            check_obstacle([0.41], math.pi / 2, 0.0, turn, (0.0, 0.0), stop)
            check_obstacle([0.60], math.pi / 2, 0.0, turn, (0.0, turn))
        check_obstacle([0.37], math.pi / 2, 0.05, 0.35, (0.0, 0.0), stop)

        check_obstacle([0.55], 0.0, 0.05, 0.0, (0.01, 0.0), slow)
        check_obstacle([0.55], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.55], math.pi, -0.04, 0.0, (-0.008, 0.0), slow)
        check_obstacle([0.55], math.pi, 0.05, 0.0, (0.05, 0.0))
