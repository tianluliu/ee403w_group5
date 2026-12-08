"""Compute heading-aware paths for the approved physical feedback profile."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import struct
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from rclpy._rclpy_pybind11 import RCLError
from rclpy.action import ActionServer, CancelResponse
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from lidar_robot.directional_navigation import SEARCH_BUDGET_S, DirectionalPlanner, Grid, scan_clear_for_spin
from lidar_robot.recovery_geometry import AxleEnvelope, departure_heading
from lidar_robot.validated_geometry import ValidatedGeometry


def _yaw(q):
    return math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)


class PhysicalPathPlanner(Node):
    def __init__(self):
        super().__init__("physical_path_planner")
        self._profile = ValidatedGeometry.load(self.declare_parameter("geometry_profile", "").value)
        self._forward = self._envelope("hold_forward")
        self._turns = {1: self._envelope("hold_rotate_left"), -1: self._envelope("hold_rotate_right")}
        self._grid = None
        self._scan = None
        self._last_route = (0.0, ())
        self._last_forward = -math.inf
        self._last_hold = -math.inf
        self._blocked_departures = deque(maxlen=8)
        self._planning = False
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="physical-path")
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._on_grid,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.create_subscription(String, "/physical/recovery", self._on_recovery, 10)
        self.create_subscription(TwistStamped, "/cmd_vel_smoothed", self._on_command, 1)
        self.create_subscription(CollisionMonitorState, "/collision_monitor_state", self._on_collision, 10)
        self._path_pub = self.create_publisher(Path, "/plan", 1)
        self._diagnostics = self.create_publisher(String, "/physical/path_feasibility", 10)
        self._warm_status = self.create_publisher(
            Bool, "/physical/planner_ready", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        resolution = self.declare_parameter("map_resolution_m", 0.05).value
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError("invalid physical map resolution")
        resolution = struct.unpack("f", struct.pack("f", resolution))[0]
        self._warmed = False
        self._warm_job = self._worker.submit(self._warm_lattice, resolution)
        self._warm_timer = self.create_timer(0.1, self._finish_warmup)
        self._action = ActionServer(
            self, ComputePathToPose, "compute_path_to_pose", execute_callback=self._execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def _warm_lattice(self, resolution):
        planner = DirectionalPlanner(Grid(1, 1, resolution, (0,)), self._profile, self._forward, self._turns)
        planner.warm_lattice()

    def _finish_warmup(self):
        if self._warm_job.done():
            self._warm_job.result()
            self._warmed = True
            self._warm_status.publish(Bool(data=True))
            self._warm_timer.cancel()
            self.get_logger().info("Fixed directional geometry ready")

    def _envelope(self, key):
        return AxleEnvelope(*json.loads(self.declare_parameter(key, "").value))

    def _on_grid(self, grid):
        self._grid = grid

    def _on_scan(self, msg):
        self._scan = msg, time.monotonic()

    def _spin_evidence(self, start_stamp):
        sample = self._scan
        if sample is None:
            return "missing_scan"
        scan, arrived = sample
        if (scan.header.frame_id != "laser" or not math.isfinite(scan.angle_min)
                or time.monotonic() - arrived >= 0.3 or not self._recent(scan.header.stamp, 0.3)):
            return "stale_or_invalid_scan"
        try:
            # Compare the scan origin with the planned axle pose in odom.
            # SLAM may not have published map->odom at the scan stamp yet.
            laser = self._tf.lookup_transform("odom", "laser", Time.from_msg(scan.header.stamp)).transform
            axle = self._tf.lookup_transform("odom", "base_link", Time.from_msg(start_stamp)).transform
        except TransformException:
            return "scan_tf_unavailable"
        q = laser.rotation
        offset = math.hypot(laser.translation.x - axle.translation.x, laser.translation.y - axle.translation.y)
        if (not math.isfinite(offset) or abs(q.x) > 0.001 or abs(q.y) > 0.001
                or not 0.999 <= math.hypot(q.z, q.w) <= 1.001):
            return "invalid_scan_pose"
        # Keep the full effective monitor radius, with the approved body
        # uncertainty as extra clearance. The planner separately checks the
        # full padded body disk against lethal and unknown map cells.
        radius = max(zone.clearance_radius for zone in self._turns.values()) + self._profile.envelope.margin
        clear = scan_clear_for_spin(scan.ranges, increment=scan.angle_increment, minimum=scan.range_min,
                                    maximum=scan.range_max, laser_offset=offset, radius=radius)
        return "clear" if clear else "spin_obstructed_or_incomplete_scan"

    def _on_command(self, msg):
        if msg.twist.linear.x > 0.0005:
            self._last_forward = time.monotonic()

    def _on_collision(self, msg):
        now = time.monotonic()
        if (msg.polygon_name in ("VelocityPolygonSlow", "VelocityPolygonHardStop")
                and now - self._last_forward < 0.25):
            self._last_hold = now

    def _on_recovery(self, msg):
        try:
            event = json.loads(msg.data)
            if event["event"] != "selected" or time.monotonic() - self._last_hold >= 5.0:
                return
            axle = self._axle()[:2]
        except (TransformException, ValueError, KeyError, TypeError):
            return
        recorded, points = self._last_route
        heading = departure_heading(points, axle) if time.monotonic() - recorded < 5.0 else None
        if heading is not None:
            self._blocked_departures.append((time.monotonic(), (*axle, heading)))

    def _recent(self, stamp, seconds):
        age = self.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds
        return 0 <= age < seconds * 1e9

    def _start(self, request):
        if request.use_start:
            if request.start.header.frame_id != "map":
                raise ValueError("start outside map frame")
            pose = request.start.pose
            return (pose.position.x, pose.position.y, _yaw(pose.orientation)), None
        transform = self._axle_transform()
        pose = transform.transform
        return (pose.translation.x, pose.translation.y, _yaw(pose.rotation)), transform.header.stamp

    def _axle(self):
        transform = self._axle_transform().transform
        return transform.translation.x, transform.translation.y, _yaw(transform.rotation)

    def _axle_transform(self):
        transform = self._tf.lookup_transform("map", "base_link", Time())
        age = (self.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds) / 1e9
        if not 0 <= age < 0.5:
            raise ValueError(f"stale map to axle transform (age={age:.3f} s)")
        return transform

    async def _execute(self, handle):
        # Keep DDS callbacks on the single-threaded ROS executor. A worker
        # runs at most one search while sensor messages continue to arrive.
        if not self._warmed:
            handle.abort()
            return ComputePathToPose.Result(error_code=ComputePathToPose.Result.TIMEOUT,
                                            error_msg="directional geometry warming")
        if self._planning:
            handle.abort()
            return ComputePathToPose.Result(error_code=ComputePathToPose.Result.TIMEOUT,
                                            error_msg="directional planner busy")
        self._planning = True
        executor = self.executor
        completion = Future(executor=executor)

        def search_finished(pending):
            try:
                completion.set_result(pending.result())
            except Exception as exc:
                completion.set_exception(exc)
            executor.wake()

        began = time.monotonic()
        self._worker.submit(self._compute, handle.request, began).add_done_callback(search_finished)
        try:
            result = await completion
        finally:
            self._planning = False

        if handle.is_cancel_requested:
            handle.canceled()
            return ComputePathToPose.Result()
        if self._diagnostics.get_subscription_count():
            self._diagnostics.publish(String(data=json.dumps({
                "stamp_ns": self.get_clock().now().nanoseconds, "reason": result.error_msg or "clear",
                "planning_s": time.monotonic() - began, "path_poses": len(result.path.poses),
                "planner_id": handle.request.planner_id or "GridBased",
                "requested_goal": [handle.request.goal.pose.position.x, handle.request.goal.pose.position.y],
                "path_goal": ([result.path.poses[-1].pose.position.x, result.path.poses[-1].pose.position.y]
                              if result.path.poses else None),
            })))
        if result.error_code == result.NONE:
            if handle.request.planner_id != "PhysicalFrontier":
                self._last_route = (time.monotonic(), tuple(
                    (item.pose.position.x, item.pose.position.y) for item in result.path.poses
                ))
                self._path_pub.publish(result.path)
            handle.succeed()
        else:
            self.get_logger().warning(f"Directional planning failed ({result.error_code}): {result.error_msg}")
            handle.abort()
        return result

    def _compute(self, request, began):
        result = ComputePathToPose.Result()

        def fail(code, reason):
            result.error_code = code
            result.error_msg = reason
            return result

        if request.planner_id not in ("", "GridBased", "PhysicalFrontier"):
            return fail(result.INVALID_PLANNER, "unknown physical planner id")
        input_deadline = began + 0.08
        grid = self._grid
        while grid is None or not self._recent(grid.header.stamp, 2.0):
            if time.monotonic() >= input_deadline:
                return fail(result.TIMEOUT, "physical global costmap unavailable")
            time.sleep(0.01)
            grid = self._grid
        info = grid.info
        origin = info.origin
        if (grid.header.frame_id != "map" or request.goal.header.frame_id != "map"
                or abs(_yaw(origin.orientation)) > 1e-6):
            return fail(result.TF_ERROR, "invalid physical planning frames")
        if (not math.isfinite(info.resolution) or info.resolution <= 0
                or len(grid.data) != info.width * info.height):
            return fail(result.UNKNOWN, "invalid physical costmap")
        # Let queued transforms arrive without accepting an older transform.
        # The ROS executor continues draining the listener while we wait.
        while True:
            try:
                start, start_stamp = self._start(request)
                break
            except (TransformException, ValueError) as exc:
                if request.use_start or time.monotonic() >= input_deadline:
                    return fail(result.TF_ERROR, str(exc))
                time.sleep(0.01)
        goal_pose = request.goal.pose
        goal = goal_pose.position.x, goal_pose.position.y, _yaw(goal_pose.orientation)
        if not all(map(math.isfinite, (*start, *goal, origin.position.x, origin.position.y))):
            return fail(result.TF_ERROR, "invalid physical planning pose")
        planner = DirectionalPlanner(
            Grid(info.width, info.height, info.resolution, grid.data, (origin.position.x, origin.position.y)),
            self._profile, self._forward, self._turns,
        )
        blocked = [departure for marked, departure in tuple(self._blocked_departures)
                   if began - marked < 60.0]
        spin = "external_start" if request.use_start else self._spin_evidence(start_stamp)
        # Scan and odom TF can arrive in either order. Use the remainder
        # of the existing input window without relaxing either freshness bound.
        while spin == "scan_tf_unavailable" and time.monotonic() < input_deadline:
            time.sleep(0.01)
            spin = self._spin_evidence(start_stamp)
        route, reason = planner.plan(start, goal, blocked_departures=blocked, verified_spin=spin == "clear",
                                     frontier_viewpoint=request.planner_id == "PhysicalFrontier",
                                     deadline=began + SEARCH_BUDGET_S)
        if not route:
            if reason == "search_deadline":
                return fail(result.TIMEOUT, reason)
            if spin in ("missing_scan", "stale_or_invalid_scan", "scan_tf_unavailable", "invalid_scan_pose"):
                return fail(result.TF_ERROR, f"{reason}: {spin}")
            return fail(result.NO_VALID_PATH, f"{reason}: {spin}")
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in route:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            path.poses.append(pose)
        result.path = path
        result.planning_time = Duration(seconds=time.monotonic() - began).to_msg()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PhysicalPathPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node._worker.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
