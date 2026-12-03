"""Verify the real Jazzy Collision Monitor with synthetic scans and no motor node."""

import json
import math
from pathlib import Path
import subprocess
import tempfile
import time
import tomllib
import unittest
import uuid

try:
    from lidar_robot.recovery_geometry import AxleEnvelope
    from lidar_robot.validated_geometry import ValidatedGeometry
    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped, TwistStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.action import BackUp
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from robot_base_bridge.physical_backup_node import PhysicalBackup
    from std_msgs.msg import String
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

        def stop_process(proc):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

        self.addCleanup(stop_process, proc)
        rclpy.init(args=[
            "--ros-args", "-r", f"__ns:=/{ns}", "-r", f"/odom:=/{ns}/odom",
            *[arg for topic in ("autonomous_keepalive", "encoders", "base_fault")
              for arg in ("-r", f"/physical/{topic}:=/{ns}/{topic}")],
        ])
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

        def publish_obstacle(ranges, angle, *, publish_scan=True, frame="base_link"):
            stamp = node.get_clock().now().to_msg()
            footprint.header.stamp = stamp
            footprint_pub.publish(footprint)
            scan = LaserScan(angle_min=angle, angle_max=angle + 0.02 * (len(ranges) - 1),
                             angle_increment=0.02, range_min=0.05, range_max=12.0,
                             ranges=ranges)
            scan.header.stamp = stamp
            scan.header.frame_id = frame
            if publish_scan:
                scan_pub.publish(scan)
            return scan.header

        def check_obstacle(ranges, angle, drive, turn, expected, zone=None, *,
                           publish_scan=True, frame="base_link"):
            stop_polygons.clear()
            commands.clear()
            states.clear()
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                cmd = TwistStamped(header=publish_obstacle(ranges, angle, publish_scan=publish_scan, frame=frame))
                cmd.header.frame_id = "base_link"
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
                ) and (stop_polygons or not publish_scan or frame != "base_link") and (zone is None or states and states[-1].polygon_name == zone):
                    if stop_polygons:
                        return [(point.x, point.y) for point in stop_polygons[-1].polygon.points]
                    return None
            log.seek(0)
            self.fail(f"Expected {zone} with velocity {expected}, got {commands[-2:]}\n{log.read()}")

        check_obstacle([1.0], 0.0, 0.05, 0.0, (0.05, 0.0))

        stop = "VelocityPolygonHardStop"
        slow = "VelocityPolygonSlow"
        reverse_slow = "VelocityPolygonSlowReverse"
        # Losing one of two returns no longer clears the stop. Losing every
        # return clears the obstacle, but does not change the selected polygon.
        forward = check_obstacle([0.39, 0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)
        self.assertEqual(forward, check_obstacle([0.39, math.inf], 0.0, 0.05, 0.0, (0.0, 0.0)))
        self.assertEqual(forward, check_obstacle([math.inf], 0.0, 0.05, 0.0, (0.05, 0.0)))
        check_obstacle([0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)

        # Keep each obstacle fixed while commanding escape in the opposite direction.
        check_obstacle([0.39], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.39], 0.0, -0.04, 0.0, (0.0, 0.0), publish_scan=False)
        check_obstacle([0.39], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.39], 0.0, -0.04, 0.0, (0.0, 0.0), frame="missing_laser_tf")
        check_obstacle([0.39], math.pi, -0.04, 0.0, (0.0, 0.0), stop)
        check_obstacle([0.39], math.pi, 0.05, 0.0, (0.05, 0.0))

        for turn in (0.35, -0.35):
            check_obstacle([0.41], math.pi / 2, 0.0, turn, (0.0, 0.0), stop)
            check_obstacle([0.60], math.pi / 2, 0.0, turn, (0.0, turn))
        check_obstacle([0.37], math.pi / 2, 0.05, 0.35, (0.0, 0.0), stop)

        check_obstacle([0.55], 0.0, 0.05, 0.0, (0.01, 0.0), slow)
        check_obstacle([0.55], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.55], math.pi, -0.025, 0.0, (-0.020, 0.0), reverse_slow)
        # Jazzy publishes polygon state on transitions. Observe normal reverse
        # before requiring a new transition back into the same slowdown zone.
        check_obstacle([1.0], math.pi, -0.04, 0.0, (-0.04, 0.0), zone="")
        check_obstacle([0.55], math.pi, -0.04, 0.0, (-0.032, 0.0), reverse_slow)
        check_obstacle([0.55], math.pi, 0.05, 0.0, (0.05, 0.0))

        check_obstacle([0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)

        # Exercise the actual recovery endpoint through the actual smoother.
        # The fixture models the controller's stopped forward command above,
        # then sends the same BackUp goal that the physical tree dispatches.
        node.destroy_publisher(cmd_pub)
        prefix = Path(get_package_prefix("nav2_velocity_smoother"))
        binary = prefix / "lib/nav2_velocity_smoother/velocity_smoother"
        smoother_params = config.split("\nvelocity_smoother:\n", 1)[1].split("\ncollision_monitor:", 1)[0]
        params = Path(work.name) / "smoother.yaml"
        params.write_text(f"/{ns}/velocity_smoother:\n" + smoother_params + "\n")
        smoother = subprocess.Popen(
            [str(binary), "--ros-args", "--params-file", str(params),
             "-r", f"__ns:=/{ns}", "-r", "cmd_vel:=cmd_vel_nav"],
            stdout=log, stderr=subprocess.STDOUT)
        self.addCleanup(stop_process, smoother)
        transition = node.create_client(ChangeState, "velocity_smoother/change_state")
        self.assertTrue(transition.wait_for_service(timeout_sec=8))
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            future = transition.call_async(ChangeState.Request(transition=Transition(id=step)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            self.assertTrue(future.done() and future.result().success)

        backup = PhysicalBackup()
        self.addCleanup(backup.destroy_node)
        self.addCleanup(backup.close)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(backup)
        self.addCleanup(executor.shutdown)
        client = ActionClient(node, BackUp, "physical_backup")
        self.addCleanup(client.destroy)
        self.assertTrue(client.wait_for_server(timeout_sec=5))
        odom_pub = node.create_publisher(Odometry, "odom", 1)
        lease_pub = node.create_publisher(String, "autonomous_keepalive", 1)
        base_pub = node.create_publisher(String, "encoders", 1)
        upstream, smoothed = [], []
        node.create_subscription(TwistStamped, "cmd_vel_nav", upstream.append, 10)
        node.create_subscription(TwistStamped, "cmd_vel_smoothed", smoothed.append, 10)

        def pump(angle, until, timeout=5.0, *, distance=0.39):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                header = publish_obstacle([distance], angle)
                odom = Odometry(child_frame_id="base_link")
                odom.header.stamp = header.stamp
                odom.header.frame_id = "odom"
                odom.pose.pose.orientation.w = 1.0
                odom_pub.publish(odom)
                lease_pub.publish(String(data="test-lease"))
                base_pub.publish(String(data=json.dumps({
                    "motion_enabled": True, "autonomous_lease_active": True,
                    "operator_hold": False, "error": None,
                })))
                end = time.monotonic() + 0.05
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=max(0.0, end - time.monotonic()))
                if until():
                    return
            self.fail("Timed out waiting for physical BackUp or routed velocity")

        def start_backup(angle, *, distance=0.39):
            pump(angle, lambda: backup._lease is not None and backup._base_status_at is not None
                 and backup._pose(time.monotonic()) is not None, distance=distance)
            upstream.clear()
            smoothed.clear()
            commands.clear()
            states.clear()
            goal = BackUp.Goal()
            goal.target.x = 0.15
            goal.speed = 0.025
            goal.time_allowance.sec = 15
            sent = client.send_goal_async(goal)
            pump(angle, sent.done, distance=distance)
            handle = sent.result()
            self.assertTrue(handle.accepted)
            return handle

        front = start_backup(0.0)
        pump(0.0, lambda: smoothed and smoothed[-1].twist.linear.x < 0
             and commands and commands[-1].twist.linear.x < 0)
        pump(math.pi, lambda: smoothed and math.isclose(smoothed[-1].twist.linear.x, -0.025, abs_tol=1e-6)
             and commands and math.isclose(commands[-1].twist.linear.x, -0.020, abs_tol=1e-6)
             and states and states[-1].polygon_name == reverse_slow, distance=0.55)
        stopped = front.cancel_goal_async()
        result = front.get_result_async()
        pump(0.0, lambda: stopped.done() and result.done() and upstream and upstream[-1].twist.linear.x == 0.0
             and commands and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)

        rear = start_backup(math.pi)
        pump(math.pi, lambda: smoothed and smoothed[-1].twist.linear.x < 0
             and states and states[-1].polygon_name == stop)
        result = rear.get_result_async()
        pump(math.pi, lambda: result.done() and upstream and upstream[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result().result.error_msg, "no measured reverse progress")
        self.assertTrue(commands)
        self.assertTrue(all(command.twist.linear.x == 0.0 for command in commands))
        self.assertEqual(upstream[-1].twist.linear.x, 0.0)

        # Exercise the gated action with a synthetic envelope and transformed
        # scan observations. The commands still traverse actual Jazzy nodes.
        backup._geometry = ValidatedGeometry(AxleEnvelope(-0.34, 0.22, -0.17, 0.20, 0.02),
                                            0.02, 0.02, 0.04, 0.04)
        backup._hard_stop = {"backward": (-0.45, 0.24, -0.40, 0.40),
                             "rotate_left": (-0.45, 0.45, -0.45, 0.45),
                             "rotate_right": (-0.45, 0.45, -0.45, 0.45)}
        backup._clearance_points = lambda _: [(-0.50, 0.0)]
        shorter = start_backup(math.pi, distance=0.50)
        pump(math.pi, lambda: commands and commands[-1].twist.linear.x < 0, distance=0.50)
        self.assertAlmostEqual(backup._action[1].limits.distance_m, 0.10)
        canceled = shorter.cancel_goal_async()
        result = shorter.get_result_async()
        pump(math.pi, lambda: canceled.done() and result.done()
             and upstream[-1].twist.linear.x == 0.0, distance=0.50)
        self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)

        for point in ((-0.25, -0.36), (-0.2422, 0.0042)):
            backup._clearance_points = lambda _, hit=point: [hit]
            trapped = start_backup(math.pi, distance=0.24)
            result = trapped.get_result_async()
            pump(math.pi, lambda: result.done() and upstream, distance=0.24)
            self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
            self.assertEqual(result.result().result.error_code, BackUp.Result.COLLISION_AHEAD)
            self.assertTrue(all(cmd.twist.linear.x == 0.0 and cmd.twist.angular.z == 0.0
                                for cmd in upstream))

        backup._geometry = ValidatedGeometry(AxleEnvelope(-0.34, 0.50, -0.35, 0.35, 0.02),
                                            0.02, 0.12, 0.04, 0.04)
        for sign in (-1, 1):
            backup._clearance_points = lambda _, side=sign: [(-0.50, 0.0), (0.30, -side * 0.46)]
            turn = start_backup(math.pi, distance=0.50)
            pump(math.pi, lambda: commands and sign * commands[-1].twist.angular.z > 0,
                 distance=0.50)
            canceled = turn.cancel_goal_async()
            result = turn.get_result_async()
            pump(math.pi, lambda: canceled.done() and result.done()
                 and upstream[-1].twist.angular.z == 0.0, distance=0.50)
            self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)
