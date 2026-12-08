"""Limit physical translating curvature before Collision Monitor checks it."""

import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from lidar_robot.governed_clearance import governed_sweep_clear
from lidar_robot.validated_geometry import ValidatedGeometry
from lidar_robot.wheel_feedback import Twist, limit_translation_curvature


class PhysicalCurvatureGovernor(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("physical_twist_governor", parameter_overrides=parameter_overrides)
        self.axis_only = self.declare_parameter("axis_only", False).value
        self.track = self.declare_parameter("track_width_m", 0.0).value
        if not 0.0 < self.track < float("inf"):
            raise ValueError("physical twist governor needs a positive measured track width")
        profile = self.declare_parameter("geometry_profile", "").value
        self._profile = ValidatedGeometry.load(profile) if profile else None
        self._grid = self._odom = None
        self._last_check = ""
        if self._profile:
            self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_grid, 1)
            self.create_subscription(Odometry, "/odom", self._on_odom, 1)
            self._status = self.create_publisher(String, "/physical/curve_guard", 10)
        self._last_origin_ns = 0
        self._last_stamp_ns = 0
        self.output = self.create_publisher(TwistStamped, "cmd_vel_smoothed", 1)
        self.create_subscription(TwistStamped, "cmd_vel_smoothed_raw", self._govern, 1)

    def _on_grid(self, msg):
        self._grid = msg, time.monotonic()

    def _on_odom(self, msg):
        self._odom = msg, time.monotonic()

    def _check_curve(self, twist):
        def fresh(sample, seconds):
            if sample is None:
                return False
            msg, received = sample
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            age = self.get_clock().now().nanoseconds - stamp
            return 0 <= age < seconds * 1e9 and time.monotonic() - received < seconds

        if not fresh(self._grid, 0.75):
            return "costmap_unavailable"
        if not fresh(self._odom, 0.15):
            return "odometry_unavailable"
        grid = self._grid[0]
        odom = self._odom[0]
        if grid.header.frame_id != "odom" or odom.header.frame_id != "odom" or odom.child_frame_id != "base_link":
            return "invalid_frames"
        origin = grid.info.origin
        body = odom.pose.pose

        def planar(q):
            return (all(map(math.isfinite, (q.x, q.y, q.z, q.w)))
                    and abs(q.x) < 0.001 and abs(q.y) < 0.001 and 0.999 <= math.hypot(q.z, q.w) <= 1.001)

        if not planar(origin.orientation) or not planar(body.orientation):
            return "invalid_pose"
        resolution = grid.info.resolution
        width, height = grid.info.width, grid.info.height
        if not math.isfinite(resolution) or resolution <= 0 or width <= 0 or height <= 0 or len(grid.data) != width * height:
            return "invalid_costmap"

        def yaw(q):
            return math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)

        angle = yaw(origin.orientation)
        dx, dy = body.position.x - origin.position.x, body.position.y - origin.position.y
        if not math.isfinite(dx) or not math.isfinite(dy):
            return "invalid_pose"
        c, s = math.cos(angle), math.sin(angle)
        pose = (c*dx + s*dy, -s*dx + c*dy, yaw(body.orientation) - angle)
        return ("clear" if governed_sweep_clear((resolution, width, height, grid.data), pose, twist, self._profile)
                else "swept_costmap_obstruction")

    def _govern(self, msg):
        if not math.isfinite(msg.twist.linear.x) or not math.isfinite(msg.twist.angular.z):
            self.output.publish(msg)
            return
        requested = Twist(msg.twist.linear.x, msg.twist.angular.z)
        limited = limit_translation_curvature(requested, self.track)
        if self._profile:
            status = self._check_curve(limited) if limited != requested else ""
            if status != self._last_check:
                self._status.publish(String(data=status or "no_modified_curve"))
                self._last_check = status
            if status and status != "clear":
                limited = Twist()
        if self.axis_only and requested.linear and requested.angular:
            limited = Twist()
        # The smoother can reuse a source stamp on several different
        # commands. Give each one a distinct stamp without making it newer.
        stamp = msg.header.stamp
        origin = stamp.sec * 1_000_000_000 + stamp.nanosec
        unique = max(self._last_stamp_ns + 1, origin - 256)
        if self._last_origin_ns <= origin and 256 < origin and unique <= origin:
            self._last_origin_ns = origin
            self._last_stamp_ns = unique
            stamp.sec, stamp.nanosec = divmod(unique, 1_000_000_000)
            msg.twist.linear.x = limited.linear
            msg.twist.angular.z = limited.angular
        else:
            # An invalid, out-of-order or exhausted stamp cannot authorize
            # motion. Preserve its age and any invalid fields for the base.
            msg.twist.linear.x = 0.0
            msg.twist.angular.z = 0.0
        self.output.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PhysicalCurvatureGovernor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
