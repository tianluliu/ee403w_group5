"""Physical Jazzy BackUp endpoint. All velocity is upstream of Collision Monitor."""

import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import BackUp
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import String

from lidar_robot.autonomous_lease import AutonomousLease
from lidar_robot.physical_retreat import PhysicalRetreat, RetreatLimits, RetreatStatus


class PhysicalBackup(Node):
    ODOM_MAX_AGE_S = 0.5
    BASE_STATUS_MAX_AGE_S = 1.5

    def __init__(self):
        super().__init__("physical_backup")
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._lease = None
        self._base_status_at = None
        self._odom = None
        self._fault = False
        self._reserved = False
        self._action = None
        self._velocity = self.create_publisher(TwistStamped, "cmd_vel_nav", 1)
        self.create_subscription(Odometry, "/odom", self._on_odom, 1)
        self.create_subscription(String, "/physical/autonomous_keepalive", self._on_keepalive, 1)
        self.create_subscription(String, "/physical/encoders", self._on_base_status, 1)
        self.create_subscription(
            String, "/physical/base_fault", self._on_fault,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._server = ActionServer(
            self, BackUp, "physical_backup", execute_callback=self._execute,
            goal_callback=self._accept_goal, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self._timer = self.create_timer(0.1, self._tick, clock=self._steady)

    @staticmethod
    def _limits(goal):
        if goal.target.y or goal.target.z:
            raise ValueError("physical BackUp accepts x-only goals")
        return RetreatLimits(abs(goal.target.x), abs(goal.speed),
                             Duration.from_msg(goal.time_allowance).nanoseconds / 1e9)

    def _on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        position = pose.position
        if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_link" or
                not all(math.isfinite(v) for v in (position.x, position.y, q.x, q.y, q.z, q.w)) or
                not 0.9 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.1):
            self._odom = None
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self._odom = ((position.x, position.y, yaw), stamp_ns, time.monotonic())

    def _pose(self, now):
        if self._odom is None:
            return None
        pose, stamp, received = self._odom
        stamp_age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if 0 <= stamp_age < self.ODOM_MAX_AGE_S and now - received < self.ODOM_MAX_AGE_S:
            return pose
        return None

    def _on_keepalive(self, msg):
        self._lease = (msg.data, time.monotonic()) if msg.data else None

    def _on_base_status(self, msg):
        try:
            status = json.loads(msg.data)
            valid = (status["motion_enabled"] is True and status["autonomous_lease_active"] is True
                     and status["operator_hold"] is False and status["error"] is None)
        except (ValueError, KeyError, TypeError):
            valid = False
        self._base_status_at = time.monotonic() if valid else None

    def _on_fault(self, _msg):
        self._fault = True
        self._tick()

    def _authorized(self, now, token):
        return (not self._fault and self._base_status_at is not None
                and now - self._base_status_at < self.BASE_STATUS_MAX_AGE_S
                and self._lease is not None and self._lease[0] == token
                and now - self._lease[1] < AutonomousLease.TIMEOUT_MS / 1000)

    def _accept_goal(self, goal):
        try:
            self._limits(goal)
        except ValueError:
            return GoalResponse.REJECT
        now = time.monotonic()
        if (self._reserved or self._lease is None or not self._authorized(now, self._lease[0])
                or self._pose(now) is None):
            return GoalResponse.REJECT
        # Reserve the captured lease before the execute callback is scheduled.
        self._reserved = True
        self._accepted_lease = self._lease[0]
        return GoalResponse.ACCEPT

    async def _execute(self, handle):
        now = time.monotonic()
        pose = self._pose(now)
        token = self._accepted_lease
        if not self._authorized(now, token) or pose is None:
            status = (RetreatStatus.ODOM_UNAVAILABLE if pose is None else RetreatStatus.AUTHORIZATION_LOST)
            try:
                if handle.is_cancel_requested:
                    status = RetreatStatus.CANCELED
                self._publish_velocity(0.0)
                return self._result(handle, status, 0.0)
            finally:
                self._reserved = False
        retreat = PhysicalRetreat(self._limits(handle.request), pose, now)
        finished = Future()
        self._action = (handle, retreat, token, finished)
        self.get_logger().info("Physical BackUp started through cmd_vel_nav")
        try:
            return await finished
        finally:
            self._action = None
            self._reserved = False

    def _publish_velocity(self, linear):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.twist.linear.x = linear
        self._velocity.publish(command)

    def _tick(self):
        if self._action is None:
            return
        handle, retreat, token, finished = self._action
        if finished.done():
            return
        now = time.monotonic()
        linear = retreat.step(now, self._pose(now), authorized=self._authorized(now, token),
                              canceled=handle.is_cancel_requested)
        self._publish_velocity(linear)
        if retreat.status == RetreatStatus.RUNNING:
            handle.publish_feedback(BackUp.Feedback(distance_traveled=retreat.distance_m))
        else:
            finished.set_result(self._result(handle, retreat.status, now - retreat.started))

    def _result(self, handle, status, elapsed_s):
        result = BackUp.Result(total_elapsed_time=Duration(seconds=elapsed_s).to_msg())
        if status == RetreatStatus.SUCCEEDED:
            handle.succeed()
        elif status == RetreatStatus.CANCELED:
            handle.canceled()
        else:
            result.error_code = {
                RetreatStatus.TIMEOUT: BackUp.Result.TIMEOUT,
                RetreatStatus.ODOM_UNAVAILABLE: BackUp.Result.TF_ERROR,
            }.get(status, BackUp.Result.UNKNOWN)
            result.error_msg = status.value
            handle.abort()
        self.get_logger().info(f"Physical BackUp ended: {status.value}")
        return result

    def close(self):
        if rclpy.ok() and self._reserved:
            self._publish_velocity(0.0)
        self._server.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = PhysicalBackup()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
