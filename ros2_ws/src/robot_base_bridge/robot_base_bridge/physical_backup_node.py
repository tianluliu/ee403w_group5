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
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from std_msgs.msg import String

from lidar_robot.autonomous_lease import AutonomousLease
from lidar_robot.physical_retreat import PhysicalRetreat, PhysicalTurn, RetreatLimits, RetreatStatus
from lidar_robot.recovery_geometry import AxleEnvelope, choose_escape
from lidar_robot.validated_geometry import ValidatedGeometry


class PhysicalBackup(Node):
    ODOM_MAX_AGE_S = 0.5
    BASE_STATUS_MAX_AGE_S = 1.5

    def __init__(self, **node_options):
        super().__init__("physical_backup", **node_options)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._lease = None
        self._base_status_at = None
        self._odom = None
        self._fault = False
        self._reserved = False
        self._action = None
        self._scan = None
        self._selected = None
        profile_path = self.declare_parameter("geometry_profile", "").value
        self._geometry = ValidatedGeometry.load(profile_path) if profile_path else None
        if self._geometry:
            self._hard_stop = {}
            for direction in ("backward", "rotate_left", "rotate_right", "forward", "fallback"):
                points = json.loads(self.declare_parameter(f"hard_stop_{direction}", "").value)
                xs, ys = zip(*points)
                self._hard_stop[direction] = AxleEnvelope(min(xs), max(xs), min(ys), max(ys), 0.0)
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, self)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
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

    def _on_scan(self, msg):
        self._scan = msg, time.monotonic()

    def _clearance_points(self, now):
        if self._scan is None or self._pose(now) is None:
            return ()
        scan, arrived = self._scan
        source = Time.from_msg(scan.header.stamp)
        clock = self.get_clock().now()
        if (scan.header.frame_id != "laser" or now - arrived >= 0.3
                or not 0 <= clock.nanoseconds - source.nanoseconds < 300_000_000
                or not scan.angle_increment > 0 or not math.isfinite(scan.angle_min)
                or not math.isfinite(scan.angle_increment)
                or len(scan.ranges) * scan.angle_increment < 6.2
                or not math.isfinite(scan.range_max) or scan.range_max < 1.0
                or not 0 <= scan.range_min < scan.range_max):
            return ()
        try:
            latest = self._tf.lookup_transform("odom", "base_link", Time())
            target = Time.from_msg(latest.header.stamp)
            if not 0 <= clock.nanoseconds - target.nanoseconds < 150_000_000:
                return ()
            transform = self._tf.lookup_transform_full(
                "base_link", target, "laser", source, "odom").transform
        except TransformException:
            return ()
        q = transform.rotation
        tx, ty = transform.translation.x, transform.translation.y
        if (not all(map(math.isfinite, (tx, ty, q.x, q.y, q.z, q.w)))
                or abs(q.x) > 0.001 or abs(q.y) > 0.001
                or not 0.999 <= math.hypot(q.z, q.w) <= 1.001):
            return ()
        c, s = 1 - 2 * q.z * q.z, 2 * q.w * q.z
        points = []
        for i, r in enumerate(scan.ranges):
            if r == -math.inf:
                # A return below the measurable range cannot be cleared.
                return ()
            if scan.range_min <= r <= scan.range_max:
                angle = scan.angle_min + i * scan.angle_increment
                x, y = r * math.cos(angle), r * math.sin(angle)
                points.append((tx + c*x - s*y, ty + s*x + c*y))
        return points

    def _monitor_clear(self, points, kind, extent=0.0):
        direction = {"reverse": "backward", "left": "rotate_left", "right": "rotate_right"}[kind]
        # Smoother may still be decelerating a previous command. Collision
        # Monitor independently gates every intermediate velocity.
        stop = self._hard_stop[direction]
        if not points:
            return False
        # A clear polygon now can still move over a fixed obstacle before the
        # maneuver finishes. Sweep the monitor's polygon to the candidate end.
        return (stop.reverse_clear(points, extent, 0.0) if kind == "reverse"
                else stop.rotation_clear(points, extent, 0.0))

    def _choose(self, now, limits):
        points = self._clearance_points(now)
        profile = self._geometry
        allowed = [kind for kind in ("reverse", "left", "right") if self._monitor_clear(points, kind)]
        if points and not allowed:
            return None, "rear and rotation HardStop envelopes obstructed"
        return choose_escape(profile.envelope, points, fresh=bool(points),
                             stopping_distance=profile.reverse_stop_m,
                             stopping_angle=profile.left_stop_rad,
                             right_stopping_angle=profile.right_stop_rad,
                             allowed=allowed, max_reverse=limits.distance_m,
                             monitor_clear=lambda kind, extent: self._monitor_clear(points, kind, extent))

    def _maneuver_clear(self, now, retreat):
        points = self._clearance_points(now)
        kind = self._selected
        profile = self._geometry
        if kind == "reverse":
            remaining = max(0.0, retreat.limits.distance_m - retreat.distance_m)
            return (self._monitor_clear(points, kind, remaining)
                    and profile.envelope.reverse_clear(points, remaining, profile.reverse_stop_m))
        remaining = math.copysign(max(0.0, abs(retreat.angle) - retreat.progress_rad), retreat.angle)
        stopping = profile.left_stop_rad if kind == "left" else profile.right_stop_rad
        return (self._monitor_clear(points, kind, remaining)
                and profile.envelope.rotation_clear(points, remaining, stopping))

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
        limits = self._limits(handle.request)
        self._selected = None
        if self._geometry:
            choice, reason = self._choose(now, limits)
            if choice is None or handle.is_cancel_requested:
                self._reserved = False
                self._publish_velocity(0.0)
                self.get_logger().warning(f"Geometry recovery rejected: {reason}")
                status = RetreatStatus.CANCELED if handle.is_cancel_requested else RetreatStatus.CLEARANCE_LOST
                return self._result(handle, status, 0.0, detail=reason)
            self._selected = choice.kind
            self.get_logger().info(f"Geometry recovery selected {choice.kind} extent {choice.extent:.3f}")
            if choice.kind == "reverse":
                limits = RetreatLimits(choice.extent, limits.speed_mps, limits.time_s)
        turn = self._selected in ("left", "right")
        retreat = (PhysicalTurn(choice.extent, pose, now, limits.time_s) if turn
                   else PhysicalRetreat(limits, pose, now))
        finished = Future()
        self._action = (handle, retreat, token, finished)
        if not turn:
            self.get_logger().info("Physical BackUp started through cmd_vel_nav")
        try:
            return await finished
        finally:
            self._action = None
            self._reserved = False

    def _publish_velocity(self, linear, angular=0.0):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.twist.linear.x = linear
        command.twist.angular.z = angular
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
        if self._selected and retreat.status == RetreatStatus.RUNNING and not self._maneuver_clear(now, retreat):
            retreat.status = RetreatStatus.CLEARANCE_LOST
            linear = 0.0
        if self._selected in ("left", "right"):
            self._publish_velocity(0.0, linear)
        else:
            self._publish_velocity(linear)
        if retreat.status == RetreatStatus.RUNNING:
            handle.publish_feedback(BackUp.Feedback(distance_traveled=retreat.distance_m))
        else:
            finished.set_result(self._result(handle, retreat.status, now - retreat.started))

    def _result(self, handle, status, elapsed_s, *, detail=""):
        result = BackUp.Result(total_elapsed_time=Duration(seconds=elapsed_s).to_msg())
        if status in (RetreatStatus.SUCCEEDED, RetreatStatus.TURN_SUCCEEDED):
            handle.succeed()
        elif status == RetreatStatus.CANCELED:
            handle.canceled()
        else:
            result.error_code = {
                RetreatStatus.TIMEOUT: BackUp.Result.TIMEOUT,
                RetreatStatus.TURN_TIMEOUT: BackUp.Result.TIMEOUT,
                RetreatStatus.ODOM_UNAVAILABLE: BackUp.Result.TF_ERROR,
                RetreatStatus.CLEARANCE_LOST: BackUp.Result.COLLISION_AHEAD,
            }.get(status, BackUp.Result.UNKNOWN)
            result.error_msg = detail or status.value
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
