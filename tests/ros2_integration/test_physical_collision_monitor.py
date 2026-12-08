"""Verify the real Jazzy Collision Monitor with synthetic scans and no motor node."""

import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import tomllib
import unittest
import uuid
from xml.etree import ElementTree

try:
    from lidar_robot.validated_geometry import CHECKS, ValidatedGeometry
    from lidar_robot.config import load_config
    from lidar_robot.kinematics import Twist
    from lidar_robot.wheel_feedback import WheelFeedback
    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
    from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped, TwistStamped
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, NavigateToPose
    from nav_msgs.msg import Odometry, Path as PathMessage
    from rclpy.action import ActionClient, ActionServer
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from robot_base_bridge.physical_backup_node import PhysicalBackup
    from robot_base_bridge.physical_twist_governor import PhysicalCurvatureGovernor
    from robot_bringup.physical import rewrite_backup_tree
    from std_msgs.msg import String
    from nav2_msgs.msg import CollisionMonitorState
    from nav2_msgs.srv import IsPathValid
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.task import Future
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
        def stop_process(proc):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

        def launch_monitor(parameters, name="collision_monitor"):
            process = subprocess.Popen(
                [str(monitor_binary), "--ros-args", "--params-file", str(parameters), "-r", f"__ns:=/{ns}",
                 "-r", f"/scan:=/{ns}/scan", "-r", f"/local_costmap/published_footprint:=/{ns}/footprint",
                 "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static", "-r", f"__node:={name}"],
                stdout=log, stderr=subprocess.STDOUT,
            )
            self.addCleanup(stop_process, process)
            return process

        monitor_binary = binary
        proc = launch_monitor(params)
        rclpy.init(args=[
            "--ros-args", "-r", f"__ns:=/{ns}", "-r", f"/odom:=/{ns}/odom",
            "-r", f"/scan:=/{ns}/scan", "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static",
            *[arg for topic in ("autonomous_keepalive", "encoders", "base_fault")
              for arg in ("-r", f"/physical/{topic}:=/{ns}/{topic}")],
        ])
        self.addCleanup(rclpy.try_shutdown)
        node = Node("fixture", namespace=ns)
        self.addCleanup(node.destroy_node)

        def activate(server, *, spin=lambda: rclpy.spin_once(node, timeout_sec=0.05)):
            transition = node.create_client(ChangeState, f"{server}/change_state")
            state = node.create_client(GetState, f"{server}/get_state")

            def wait_until(ready, deadline):
                while not ready() and time.monotonic() < deadline:
                    spin()
                return ready()

            def fail(detail):
                log.seek(0)
                self.fail(f"{server}: {detail}\n{log.read()}")

            def read_state(deadline):
                while time.monotonic() < deadline:
                    reply = state.call_async(GetState.Request())
                    if wait_until(reply.done, min(deadline, time.monotonic() + 1.0)):
                        return reply.result().current_state.id
                    state.remove_pending_request(reply)
                fail("get_state response timed out")

            try:
                if not wait_until(lambda: transition.service_is_ready() and state.service_is_ready(),
                                  time.monotonic() + 8.0):
                    fail("lifecycle services did not appear")
                current = read_state(time.monotonic() + 8.0)
                if current != State.PRIMARY_STATE_UNCONFIGURED:
                    fail(f"expected an unconfigured node, observed state {current}")

                for step, expected in ((Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE),
                                       (Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE)):
                    reply = transition.call_async(ChangeState.Request(transition=Transition(id=step)))
                    deadline = time.monotonic() + 12.0
                    wait_until(reply.done, time.monotonic() + 1.0)
                    while time.monotonic() < deadline:
                        # A transition can finish even when DDS loses its reply.
                        # Check the actual state before advancing. Never resend it.
                        current = read_state(deadline)
                        if reply.done() and not reply.result().success:
                            fail(f"transition {step} rejected in state {current}")
                        if current == expected:
                            transition.remove_pending_request(reply)
                            break
                    else:
                        fail(f"transition {step} expected state {expected}, last observed {current}")
            finally:
                node.destroy_client(state)
                node.destroy_client(transition)

        activate("collision_monitor")

        tf_pub = node.create_publisher(
            TFMessage, "tf_static", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        identity = TransformStamped(child_frame_id="laser")
        identity.header.frame_id = "base_link"
        identity.transform.rotation.w = 1.0
        world = TransformStamped(child_frame_id="odom")
        world.header.frame_id = "map"
        world.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[identity, world]))
        dynamic_tf = node.create_publisher(TFMessage, "tf", 10)
        pose = [0.0, 0.0, 0.0]
        tf_enabled = True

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

        def publish_obstacle(ranges, angle, *, publish_scan=True, frame="base_link",
                             increment=0.02, capture_stamp=None):
            now = node.get_clock().now()
            stamp = (now - Duration(nanoseconds=1_000_000)).to_msg()
            axle = TransformStamped(child_frame_id="base_link")
            axle.header.frame_id = "odom"
            axle.header.stamp = now.to_msg()
            axle.transform.translation.x, axle.transform.translation.y = pose[:2]
            axle.transform.rotation.z = math.sin(pose[2] / 2)
            axle.transform.rotation.w = math.cos(pose[2] / 2)
            # The scan precedes the newest odom TF and is bracketed by TF.
            if tf_enabled:
                dynamic_tf.publish(TFMessage(transforms=[axle]))
            footprint.header.stamp = stamp
            footprint_pub.publish(footprint)
            scan = LaserScan(angle_min=angle, angle_max=angle + increment * (len(ranges) - 1),
                             angle_increment=increment, range_min=0.05, range_max=12.0,
                             ranges=ranges)
            scan.header.stamp = capture_stamp if capture_stamp is not None else stamp
            scan.header.frame_id = frame
            if publish_scan:
                scan_pub.publish(scan)
            return scan.header, axle.header.stamp

        def check_obstacle(ranges, angle, drive, turn, expected, zone=None, *,
                           publish_scan=True, frame="base_link", fixture_executor=None,
                           stable_period=0.0):
            stop_polygons.clear()
            commands.clear()
            states.clear()
            deadline = time.monotonic() + 5
            matched_at = None
            while time.monotonic() < deadline:
                header, _ = publish_obstacle(ranges, angle, publish_scan=publish_scan, frame=frame)
                cmd = TwistStamped(header=header)
                cmd.header.frame_id = "base_link"
                cmd.twist.linear.x = drive
                cmd.twist.angular.z = turn
                cmd_pub.publish(cmd)
                until = time.monotonic() + 0.05
                while time.monotonic() < until:
                    rclpy.spin_once(node, executor=fixture_executor,
                                    timeout_sec=max(0.0, until - time.monotonic()))
                if len(commands) >= 2 and all(
                    math.isclose(msg.twist.linear.x, expected[0], abs_tol=1e-6)
                    and math.isclose(msg.twist.angular.z, expected[1], abs_tol=1e-6)
                    for msg in commands[-2:]
                ) and (stop_polygons or not publish_scan or frame != "base_link") and (zone is None or states and states[-1].polygon_name == zone):
                    if matched_at is None:
                        matched_at = time.monotonic()
                    if time.monotonic() - matched_at >= stable_period:
                        if stop_polygons:
                            return [(point.x, point.y) for point in stop_polygons[-1].polygon.points]
                        return None
                else:
                    matched_at = None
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

        check_obstacle([0.55], 0.0, 0.05, 0.0, (0.01, 0.0), slow, stable_period=3.0)
        drive = WheelFeedback(load_config(root / "config/robot.toml"))
        self.assertGreater(len(commands), 30)
        self.assertTrue(all(drive.operating_command(Twist(msg.twist.linear.x, msg.twist.angular.z)) == Twist()
                            for msg in commands[-30:]))
        check_obstacle([0.55], 0.0, -0.04, 0.0, (-0.04, 0.0))
        check_obstacle([0.55], math.pi, -0.025, 0.0, (-0.020, 0.0), reverse_slow)
        # Jazzy publishes polygon state on transitions. Observe normal reverse
        # before requiring a new transition back into the same slowdown zone.
        check_obstacle([1.0], math.pi, -0.04, 0.0, (-0.04, 0.0), zone="")
        check_obstacle([0.55], math.pi, -0.04, 0.0, (-0.032, 0.0), reverse_slow)
        check_obstacle([0.55], math.pi, 0.05, 0.0, (0.05, 0.0))

        check_obstacle([0.39], 0.0, 0.05, 0.0, (0.0, 0.0), stop)

        # Drive a recorded high-curvature request through the actual
        # governor and Collision Monitor before returning to the recovery graph.
        node.destroy_publisher(cmd_pub)
        track = tomllib.loads((root / "config/robot.toml").read_text())["drivetrain"]["track_width_m"]
        governor = PhysicalCurvatureGovernor(parameter_overrides=[Parameter("track_width_m", value=track)])
        self.addCleanup(governor.destroy_node)
        governor_executor = SingleThreadedExecutor()
        self.addCleanup(governor_executor.shutdown)
        governor_executor.add_node(governor)
        cmd_pub = node.create_publisher(TwistStamped, "cmd_vel_smoothed_raw", 1)
        governed_samples = []
        governed_sub = node.create_subscription(TwistStamped, "cmd_vel_smoothed", governed_samples.append, 10)
        yaw = (0.035 - 0.020) * 2 / track
        for sign in (-1, 1):
            check_obstacle([1.0], 0.0, 0.035, sign * 0.164,
                           (0.035, sign * yaw), fixture_executor=governor_executor)
            check_obstacle([0.55], 0.0, 0.035, sign * 0.164,
                           (0.007, sign * yaw * 0.20), slow, fixture_executor=governor_executor)
            check_obstacle([0.39], 0.0, 0.035, sign * 0.164,
                           (0.0, 0.0), stop, fixture_executor=governor_executor)
            check_obstacle([1.0], 0.0, 0.035, sign * 0.164,
                           (0.035, sign * yaw), zone="", fixture_executor=governor_executor)
        stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in governed_samples]
        self.assertEqual(len(stamps), len(set(stamps)))
        self.assertIn((commands[-1].header.stamp.sec, commands[-1].header.stamp.nanosec), stamps)
        # Two different smoother updates may carry one source stamp.
        origin = node.get_clock().now()
        tagged = []
        for angular in (-0.08, -0.4):
            msg = TwistStamped()
            msg.header.stamp = origin.to_msg()
            msg.twist.angular.z = angular
            governor._govern(msg)
            tagged.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        self.assertLessEqual(origin.nanoseconds - 256, tagged[0])
        self.assertLess(tagged[0], tagged[1])
        self.assertLessEqual(tagged[1], origin.nanoseconds)
        # Keep the governor out of the unchanged lifecycle/recovery cases.
        node.destroy_subscription(governed_sub)
        governor_executor.remove_node(governor)
        governor.destroy_publisher(governor.output)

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
        activate("velocity_smoother")

        backup = PhysicalBackup()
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
        upstream, smoothed, recovery_events = [], [], []
        node.create_subscription(String, "/physical/recovery", lambda m: recovery_events.append(json.loads(m.data)), 10)
        node.create_subscription(TwistStamped, "cmd_vel_nav", upstream.append, 10)
        node.create_subscription(TwistStamped, "cmd_vel_smoothed", smoothed.append, 10)

        scene = None
        scan_enabled = True
        odometry_valid = True
        operator_hold = False
        capture = None

        def pump(angle, until, timeout=5.0, *, distance=0.39, min_cycles=1):
            nonlocal capture
            deadline = time.monotonic() + timeout
            cycles = 0
            while time.monotonic() < deadline:
                if scene is None:
                    header, odom_stamp = publish_obstacle([distance], angle)
                else:
                    increment = math.tau / 720
                    ranges = [math.inf] * 720
                    # Model a scan whose exact capture transform has already
                    # crossed DDS. Match its ranges to that same axle pose.
                    capture_stamp, capture_pose = capture if capture is not None else (None, pose)
                    c, s = math.cos(capture_pose[2]), math.sin(capture_pose[2])
                    for world_x, world_y in scene:
                        dx, dy = world_x - capture_pose[0], world_y - capture_pose[1]
                        x, y = c*dx + s*dy, -s*dx + c*dy
                        i = round((math.atan2(y, x) + math.pi) / increment) % len(ranges)
                        ranges[i] = math.hypot(x, y)
                    header, odom_stamp = publish_obstacle(
                        ranges, -math.pi, frame="laser", increment=increment,
                        capture_stamp=capture_stamp, publish_scan=scan_enabled and capture_stamp is not None)
                    capture = odom_stamp, tuple(pose)
                odom = Odometry(child_frame_id="base_link")
                odom.header.stamp = odom_stamp
                odom.header.frame_id = "odom"
                odom.pose.pose.position.x = pose[0] if odometry_valid else math.nan
                odom.pose.pose.position.y = pose[1]
                odom.pose.pose.orientation.z = math.sin(pose[2] / 2)
                odom.pose.pose.orientation.w = math.cos(pose[2] / 2)
                odom_pub.publish(odom)
                lease_pub.publish(String(data="test-lease"))
                base_pub.publish(String(data=json.dumps({
                    "motion_enabled": True, "autonomous_lease_active": True,
                    "operator_hold": operator_hold, "error": None,
                })))
                end = time.monotonic() + 0.05
                while time.monotonic() < end:
                    executor.spin_once(timeout_sec=max(0.0, end - time.monotonic()))
                cycles += 1
                if cycles >= min_cycles and until():
                    return
            self.fail(f"Timed out waiting for physical BackUp or routed velocity with scene {scene}")

        def start_backup(angle, *, distance=0.39):
            pump(angle, lambda: backup._lease is not None and backup._base_status_at is not None
                 and backup._pose(time.monotonic()) is not None
                 and (scene is None or bool(backup._clearance_points(time.monotonic()))),
                 distance=distance, min_cycles=3)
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

        # Recreate the endpoint with its launch-time profile, real scan
        # subscription and real TF lookup. Motors are absent from this graph.
        executor.remove_node(backup)
        backup.close()
        backup.destroy_node()
        profile_data = dict(rear=-0.34, front=0.50, right=-0.35, left=0.35, margin=0.02,
                            forward_stop_m=0.02, reverse_stop_m=0.06,
                            left_stop_rad=0.04, right_stop_rad=0.04,
                            evidence="synthetic integration fixture", deployment_approved=True)
        profile_data.update(dict.fromkeys(CHECKS, True))
        profile = Path(work.name) / "geometry.json"
        supplied_profile = os.environ.get("EE403W_RECOVERY_TEST_PROFILE")
        profile.write_text(Path(supplied_profile).read_text() if supplied_profile else json.dumps(profile_data))
        import yaml
        monitor_config = yaml.safe_load(config)["collision_monitor"]
        hard = monitor_config["ros__parameters"]["VelocityPolygonHardStop"]
        polygons = ValidatedGeometry.load(profile).hard_stop_polygons(hard)
        for kind, points in polygons.items():
            hard[kind]["points"] = points
        profile_config = Path(work.name) / "collision_geometry.yaml"
        profile_monitor = "collision_monitor_geometry"
        profile_config.write_text(yaml.safe_dump({f"/{ns}/{profile_monitor}": monitor_config}))
        stop_process(proc)
        executor.remove_node(node)
        launch_monitor(profile_config, name=profile_monitor)
        activate(profile_monitor)
        executor.add_node(node)
        geometry_params = [Parameter("geometry_profile", value=str(profile))]
        geometry_params += [Parameter(f"hard_stop_{kind}", value=points)
                            for kind, points in polygons.items()]
        backup = PhysicalBackup(parameter_overrides=geometry_params)
        self.addCleanup(backup.destroy_node)
        self.addCleanup(backup.close)
        executor.add_node(backup)

        # Use a return inside the generated forward stop but outside
        # the reverse stop, including when exercising the installed profile.
        forward_face = max(x for x, _ in json.loads(polygons["forward"]))
        reverse_face = max(x for x, _ in json.loads(polygons["backward"]))
        scene = [((forward_face + reverse_face) / 2, 0.0)]
        pump(0.0, lambda: bool(backup._clearance_points(time.monotonic())))
        forward_pub = node.create_publisher(TwistStamped, "cmd_vel_nav", 1)

        def front_stopped():
            command = TwistStamped()
            command.header.stamp = node.get_clock().now().to_msg()
            command.header.frame_id = "base_link"
            command.twist.linear.x = 0.05
            forward_pub.publish(command)
            return (smoothed and smoothed[-1].twist.linear.x > 0.0 and commands
                    and commands[-1].twist.linear.x == 0.0 and states
                    and states[-1].polygon_name == stop)

        pump(0.0, front_stopped, min_cycles=3)
        node.destroy_publisher(forward_pub)
        clear = start_backup(0.0)
        result = clear.get_result_async()
        pump(0.0, lambda: commands and commands[-1].twist.linear.x < 0)
        pose[0] = -0.151
        pump(0.0, lambda: result.done() and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        pose[0] = 0.0

        # The body could retreat 0.15 m, but the final portion would put
        # this stationary wall inside the monitor polygon. Select 0.10 m.
        scene = [(-0.575, 0.0)]
        shorter = start_backup(math.pi)
        pump(math.pi, lambda: commands and commands[-1].twist.linear.x < 0)
        self.assertAlmostEqual(backup._action[1].limits.distance_m, 0.10)
        result = shorter.get_result_async()
        # Keep each synthetic pose update below the remaining 25 mm
        # clearance, including when TF reaches the consumer before odometry.
        for progress_mm in range(15, 91, 15):
            pose[0] = -progress_mm / 1000
            pump(math.pi, lambda: commands and commands[-1].twist.linear.x < 0, min_cycles=3)
        pose[0] = -0.101
        pump(math.pi, lambda: result.done() and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        pose[0] = 0.0

        # A new obstacle between selection and the first motion sample
        # invalidates 0.15 m but leaves a shorter retreat available.
        scene = [(-0.72, 0.0)]
        selected = start_backup(math.pi)
        pump(math.pi, lambda: backup._action is not None and backup._action[1] is not None)
        self.assertAlmostEqual(backup._action[1].limits.distance_m, 0.15)
        scene = [(-0.575, 0.0)]
        pump(math.pi, lambda: any(e["event"] == "reselecting" for e in recovery_events))
        self.assertAlmostEqual(backup._action[1].limits.distance_m, 0.10)
        self.assertTrue(upstream and all(cmd.twist.linear.x == 0.0 for cmd in upstream))
        result = selected.get_result_async()
        cancel = selected.cancel_goal_async()
        pump(math.pi, lambda: cancel.done() and result.done())
        self.assertEqual(result.result().status, GoalStatus.STATUS_CANCELED)

        scene = [(0.8, 0.0)]
        held = start_backup(math.pi)
        pump(math.pi, lambda: upstream and upstream[-1].twist.linear.x < 0)
        tf_enabled = False
        recovery_events.clear()
        pump(math.pi, lambda: any(e["event"] == "stationary_reacquire" and
                                 e["reason"] in ("scan_tf_unavailable", "stale_tf") for e in recovery_events)
             and upstream[-1].twist.linear.x == 0.0)
        self.assertFalse(held.get_result_async().done())
        tf_enabled = True
        pump(math.pi, lambda: any(e["event"] == "reacquired" for e in recovery_events)
             and upstream[-1].twist.linear.x < 0)
        result = held.get_result_async()
        pose[0] = -0.151
        pump(math.pi, lambda: result.done() and upstream[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        pose[0] = 0.0

        for scene in ([(-0.25, -0.36), (-0.22, -0.355)], [(-0.2422, 0.0042)]):
            trapped = start_backup(math.pi)
            result = trapped.get_result_async()
            pump(math.pi, lambda: result.done() and upstream)
            self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
            self.assertEqual(result.result().result.error_code, BackUp.Result.COLLISION_AHEAD)
            self.assertTrue(all(cmd.twist.linear.x == 0.0 and cmd.twist.angular.z == 0.0
                                for cmd in upstream))

        # Make the real Jazzy tree start recovery after a FollowPath failure.
        # The outer result must preserve the recovery error for STOP/TRAPPED.
        nav_prefix = Path(get_package_prefix("nav2_bt_navigator"))
        nav_share = Path(get_package_share_directory("nav2_bt_navigator"))
        tree = ElementTree.parse(nav_share / "behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml")
        rewrite_backup_tree(tree, geometry_aware=True, low_resource=True)
        tree_file = Path(work.name) / "nav_tree.xml"
        tree.write(tree_file)
        nav_settings = yaml.safe_load(config)["bt_navigator"]
        nav_settings["ros__parameters"].update(
            navigators=["navigate_to_pose"], odom_topic="odom",
            default_nav_to_pose_bt_xml=str(tree_file),
            error_code_names=["compute_path_error_code", "follow_path_error_code", "backup_code_id"])
        nav_params = Path(work.name) / "navigator.yaml"
        nav_params.write_text(yaml.safe_dump({f"/{ns}/bt_navigator": nav_settings}))

        target = PoseStamped()
        target.header.frame_id = "map"
        target.pose.position.x = 2.0
        target.pose.orientation.w = 1.0
        planner_starts = []
        validity_checks = []
        invalidate_next_path = False
        finish_following = None

        def plan(handle):
            planner_starts.append(time.monotonic())
            handle.succeed()
            return ComputePathToPose.Result(path=PathMessage(header=target.header, poses=[target]))

        async def follow(handle):
            if finish_following is not None:
                await finish_following
                handle.succeed()
                return FollowPath.Result()
            if pose[0] < -0.14:
                handle.succeed()
                return FollowPath.Result()
            handle.abort()
            return FollowPath.Result(error_code=FollowPath.Result.FAILED_TO_MAKE_PROGRESS)

        def path_valid(_request, response):
            nonlocal invalidate_next_path
            response.is_valid = not invalidate_next_path
            validity_checks.append(response.is_valid)
            invalidate_next_path = False
            return response

        validity = node.create_service(IsPathValid, "is_path_valid", path_valid)
        self.addCleanup(node.destroy_service, validity)
        planner = ActionServer(node, ComputePathToPose, "compute_path_to_pose", plan)
        self.addCleanup(planner.destroy)
        controller = ActionServer(node, FollowPath, "follow_path", follow)
        self.addCleanup(controller.destroy)
        navigator = subprocess.Popen(
            [str(nav_prefix / "lib/nav2_bt_navigator/bt_navigator"), "--ros-args",
             "--params-file", str(nav_params), "-r", f"__ns:=/{ns}",
             "-r", f"/tf:=/{ns}/tf", "-r", f"/tf_static:=/{ns}/tf_static"],
            stdout=log, stderr=subprocess.STDOUT)
        self.addCleanup(stop_process, navigator)
        # Keep odometry, scans, TF and recovery readiness flowing while
        # the navigator discovers its action servers and changes state.
        activate("bt_navigator", spin=lambda: pump(math.pi, lambda: True))
        navigate = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.addCleanup(navigate.destroy)
        pump(math.pi, navigate.server_is_ready)

        # Wait for fresh recovery inputs after navigator activation.
        pump(
            math.pi,
            lambda: (
                backup._pose(time.monotonic()) is not None
                and bool(backup._clearance_points(time.monotonic()))
                and backup._lease is not None
                and backup._authorized(
                    time.monotonic(), backup._lease[0]
                )
            ),
            min_cycles=5
        )

        sent = navigate.send_goal_async(NavigateToPose.Goal(pose=target))
        upstream.clear()
        pump(math.pi, sent.done)
        self.assertTrue(sent.result().accepted)
        result = sent.result().get_result_async()
        pump(math.pi, lambda: result.done() and upstream)
        self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result().result.error_code, BackUp.Result.COLLISION_AHEAD)
        self.assertTrue(upstream)
        self.assertTrue(all(cmd.twist.linear.x == 0.0 and cmd.twist.angular.z == 0.0
                            for cmd in upstream))

        # A new goal in a recoverable scene reaches the same routing chain,
        # then the behavior tree requests a new plan after measured travel.
        scene = [(0.53, 0.0)]
        pump(0.0, lambda: bool(backup._clearance_points(time.monotonic())), min_cycles=3)
        plans_before = len(planner_starts)
        sent = navigate.send_goal_async(NavigateToPose.Goal(pose=target))
        commands.clear()
        pump(0.0, sent.done)
        self.assertTrue(sent.result().accepted)
        result = sent.result().get_result_async()
        pump(0.0, lambda: commands and commands[-1].twist.linear.x < 0)
        pose[0] = -0.151
        pump(0.0, result.done)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        self.assertGreaterEqual(len(planner_starts) - plans_before, 2)
        pose[0] = 0.0

        # A valid route is reused while FollowPath runs. A changed obstacle
        # can invalidate that route and force a replacement on the next check.
        finish_following = Future()
        checks_before = len(validity_checks)
        sent = navigate.send_goal_async(NavigateToPose.Goal(pose=target))
        pump(0.0, sent.done)
        self.assertTrue(sent.result().accepted)
        result = sent.result().get_result_async()
        pump(0.0, lambda: len(validity_checks) >= checks_before + 2)
        plans_before = len(planner_starts)
        checks_before = len(validity_checks)
        pump(0.0, lambda: len(validity_checks) >= checks_before + 2)
        self.assertEqual(len(planner_starts), plans_before)
        invalidate_next_path = True
        pump(0.0, lambda: len(planner_starts) > plans_before)
        self.assertIn(False, validity_checks[checks_before:])
        finish_following.set_result(None)
        pump(0.0, result.done)
        self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
        finish_following = None

        for sign in (-1, 1):
            scene = [(-0.499, 0.0), (0.30, -sign * 0.46)]
            turn = start_backup(math.pi)
            pump(math.pi, lambda: commands and sign * commands[-1].twist.angular.z > 0)
            result = turn.get_result_async()
            pose[2] = sign * 0.36
            pump(math.pi, lambda: result.done() and commands[-1].twist.angular.z == 0.0)
            self.assertEqual(result.result().status, GoalStatus.STATUS_SUCCEEDED)
            pose[2] = 0.0

        scene = [(0.60, 0.0)]
        reverse = start_backup(0.0)
        result = reverse.get_result_async()
        pump(0.0, lambda: commands and commands[-1].twist.linear.x < 0)
        scan_enabled = False
        pump(0.0, lambda: result.done() and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().result.error_code, BackUp.Result.COLLISION_AHEAD)

        scan_enabled = True
        reverse = start_backup(0.0)
        result = reverse.get_result_async()
        pump(0.0, lambda: commands and commands[-1].twist.linear.x < 0)
        odometry_valid = False
        pump(0.0, lambda: result.done() and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().status, GoalStatus.STATUS_ABORTED)
        self.assertEqual(result.result().result.error_code, BackUp.Result.TF_ERROR)

        odometry_valid = True
        reverse = start_backup(0.0)
        result = reverse.get_result_async()
        pump(0.0, lambda: commands and commands[-1].twist.linear.x < 0)
        operator_hold = True
        pump(0.0, lambda: result.done() and commands[-1].twist.linear.x == 0.0)
        self.assertEqual(result.result().result.error_msg, "physical fault or autonomous lease unavailable")
