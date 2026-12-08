"""Limit physical translating curvature before Collision Monitor checks it."""

import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from lidar_robot.wheel_feedback import Twist, limit_translation_curvature


class PhysicalCurvatureGovernor(Node):
    def __init__(self, *, parameter_overrides=None):
        super().__init__("physical_twist_governor", parameter_overrides=parameter_overrides)
        self.track = self.declare_parameter("track_width_m", 0.0).value
        if not 0.0 < self.track < float("inf"):
            raise ValueError("physical twist governor needs a positive measured track width")
        self._last_origin_ns = 0
        self._last_stamp_ns = 0
        self.output = self.create_publisher(TwistStamped, "cmd_vel_smoothed", 1)
        self.create_subscription(TwistStamped, "cmd_vel_smoothed_raw", self._govern, 1)

    def _govern(self, msg):
        if not math.isfinite(msg.twist.linear.x) or not math.isfinite(msg.twist.angular.z):
            self.output.publish(msg)
            return
        limited = limit_translation_curvature(Twist(msg.twist.linear.x, msg.twist.angular.z), self.track)
        # The smoother can reuse a source stamp on several different
        # commands. Give each one a distinct stamp without making it newer.
        stamp = msg.header.stamp
        origin = stamp.sec * 1_000_000_000 + stamp.nanosec
        unique = max(self._last_stamp_ns + 1, origin - 256)
        if self._last_origin_ns <= origin and 256 < origin and unique <= origin:
            self._last_origin_ns = origin
            self._last_stamp_ns = unique
            stamp.sec, stamp.nanosec = divmod(unique, 1_000_000_000)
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
