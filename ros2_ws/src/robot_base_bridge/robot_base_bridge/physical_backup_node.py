"""Physical Jazzy BackUp endpoint. All velocity is upstream of Collision Monitor."""

from dataclasses import dataclass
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
from lidar_robot.wheel_feedback import FEEDBACK_PROFILE, MIN_REVERSE_MPS


@dataclass(frozen=True)
class Clearance:
    points: tuple = ()
    pose: tuple | None = None
    reason: str = ""
    detail: str = ""
    scan_stamp_ns: int | None = None
    tf_stamp_ns: int | None = None


class PhysicalBackup(Node):
    ODOM_MAX_AGE_S = 0.5
    BASE_STATUS_MAX_AGE_S = 1.5
    REACQUIRE_S = 0.6
    STATIONARY_PRECHECK_S = 0.15
    TRANSIENT = {"missing_scan", "stale_scan", "missing_tf", "scan_tf_unavailable", "stale_tf",
                 "odometry_unavailable", "waiting_for_stationary"}

    def __init__(self, **node_options):
        super().__init__("physical_backup", **node_options)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._lease = None
        self._base_status_at = None
        self._odom = None
        self._stationary = False
        self._fault = False
        self._reserved = False
        self._action = None
        self._scan = None
        self._selected = None
        profile_path = self.declare_parameter("geometry_profile", "").value
        self._geometry = ValidatedGeometry.load(profile_path) if profile_path else None
        if self._geometry:
            self._turn_slow = {}
            for kind in ("left", "right"):
                bounds = self.declare_parameter(f"slow_rotate_{kind}", "").value
                if bounds:
                    self._turn_slow[kind] = AxleEnvelope(*json.loads(bounds))
            self._hard_stop = {}
            for direction in ("backward", "rotate_left", "rotate_right", "forward", "fallback"):
                points = json.loads(self.declare_parameter(f"hard_stop_{direction}", "").value)
                xs, ys = zip(*points)
                self._hard_stop[direction] = AxleEnvelope(min(xs), max(xs), min(ys), max(ys), 0.0)
            self._tf = Buffer()
            self._tf_listener = TransformListener(self._tf, self)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self._velocity = self.create_publisher(TwistStamped, "cmd_vel_nav", 1)
        self._diagnostics = self.create_publisher(String, "/physical/recovery", 10)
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
        twist = msg.twist.twist
        self._stationary = (abs(twist.linear.x) <= 0.005 and abs(twist.angular.z) <= 0.03)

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
        return self._clearance(now).points

    def _clearance(self, now):
        if self._pose(now) is None:
            return Clearance(reason="odometry_unavailable")
        if self._scan is None:
            return Clearance(reason="missing_scan")
        scan, arrived = self._scan
        source = Time.from_msg(scan.header.stamp)
        clock = self.get_clock().now()
        stamps = {"scan_stamp_ns": source.nanoseconds}
        if now - arrived >= 0.3 or not 0 <= clock.nanoseconds - source.nanoseconds < 300_000_000:
            return Clearance(reason="stale_scan", **stamps)
        if (scan.header.frame_id != "laser" or not math.isfinite(scan.angle_min)
                or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0
                or not math.isfinite(scan.range_max) or scan.range_max < 1.0
                or not 0 <= scan.range_min < scan.range_max):
            return Clearance(reason="invalid_scan", **stamps)
        if len(scan.ranges) * scan.angle_increment < 6.2:
            return Clearance(reason="insufficient_coverage", **stamps)
        try:
            latest = self._tf.lookup_transform("odom", "base_link", Time())
        except TransformException as exc:
            return Clearance(reason="missing_tf", detail=str(exc), **stamps)
        target = Time.from_msg(latest.header.stamp)
        stamps["tf_stamp_ns"] = target.nanoseconds
        if not 0 <= clock.nanoseconds - target.nanoseconds < 150_000_000:
            return Clearance(reason="stale_tf", **stamps)
        try:
            transform = self._tf.lookup_transform_full(
                "base_link", target, "laser", source, "odom").transform
        except TransformException as exc:
            return Clearance(reason="scan_tf_unavailable", detail=str(exc), **stamps)

        def planar(transform):
            q = transform.rotation
            tx, ty = transform.translation.x, transform.translation.y
            if (not all(map(math.isfinite, (tx, ty, q.x, q.y, q.z, q.w)))
                    or abs(q.x) > 0.001 or abs(q.y) > 0.001
                    or not 0.999 <= math.hypot(q.z, q.w) <= 1.001):
                return None
            return tx, ty, math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)

        pose, laser = planar(latest.transform), planar(transform)
        if pose is None or laser is None:
            return Clearance(reason="invalid_tf", **stamps)
        tx, ty, yaw = laser
        c, s = math.cos(yaw), math.sin(yaw)
        points = []
        unknown_run = 0
        # Check across the scan seam too. Positive infinity is a clear ray.
        for r in (*scan.ranges, *scan.ranges[:max(1, math.ceil(0.08 / scan.angle_increment))]):
            if math.isnan(r) or math.isfinite(r) and r > scan.range_max:
                unknown_run += 1
                if unknown_run * scan.angle_increment >= 0.08:
                    return Clearance(reason="insufficient_coverage", detail="invalid angular sector", **stamps)
            else:
                unknown_run = 0
        for i, r in enumerate(scan.ranges):
            if r == -math.inf or math.isfinite(r) and r < scan.range_min:
                return Clearance(reason="insufficient_coverage", detail="return below measurable range", **stamps)
            if scan.range_min <= r <= scan.range_max:
                angle = scan.angle_min + i * scan.angle_increment
                x, y = r * math.cos(angle), r * math.sin(angle)
                points.append((tx + c*x - s*y, ty + s*x + c*y))
        if not points:
            return Clearance(reason="insufficient_coverage", detail="no valid returns", **stamps)
        return Clearance(tuple(points), pose, **stamps)

    def _report(self, event, sample=None, *, reason="", detail="", **motion):
        data = {"event": event, "reason": reason, "detail": detail, "maneuver": self._selected,
                "stamp_ns": self.get_clock().now().nanoseconds, **motion}
        if sample:
            data.update(scan_stamp_ns=sample.scan_stamp_ns, tf_stamp_ns=sample.tf_stamp_ns)
        self._diagnostics.publish(String(data=json.dumps(data)))

    def _monitor_clear(self, points, kind, extent=0.0):
        direction = {"reverse": "backward", "left": "rotate_left", "right": "rotate_right"}[kind]
        # Smoother may still be decelerating a previous command. Collision
        # Monitor independently gates every intermediate velocity.
        stop = self._hard_stop[direction]
        if not points:
            return False
        # A clear polygon now can still move over a fixed obstacle before the
        # maneuver finishes. Sweep the monitor's polygon to the candidate end.
        if kind == "reverse":
            return stop.reverse_clear(points, extent, 0.0)
        slow = self._turn_slow.get(kind)
        return stop.rotation_clear(points, extent, 0.0) and (
            slow is None or slow.rotation_clear(points, extent, 0.0))

    def _choose(self, points, limits):
        profile = self._geometry
        allowed = [kind for kind in ("reverse", "left", "right") if self._monitor_clear(points, kind)]
        if profile.drive_control == FEEDBACK_PROFILE and limits.speed_mps < MIN_REVERSE_MPS:
            allowed = [kind for kind in allowed if kind != "reverse"]
        if points and not allowed:
            return None, "no direction clears HardStop and feasible turn-slowdown constraints"
        return choose_escape(profile.envelope, points, fresh=bool(points),
                             stopping_distance=profile.reverse_stop_m,
                             stopping_angle=profile.left_stop_rad,
                             right_stopping_angle=profile.right_stop_rad,
                             allowed=allowed, max_reverse=limits.distance_m,
                             monitor_clear=lambda kind, extent: self._monitor_clear(points, kind, extent))

    def _maneuver_clear(self, points, retreat):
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
        except ValueError as exc:
            self._report("goal_rejected", reason="invalid_goal", detail=str(exc))
            return GoalResponse.REJECT
        now = time.monotonic()
        if self._reserved:
            self._report("goal_rejected", reason="busy")
            return GoalResponse.REJECT
        if self._lease is None or not self._authorized(now, self._lease[0]):
            self._report("goal_rejected", reason="authorization_unavailable")
            return GoalResponse.REJECT
        if self._geometry is None and self._pose(now) is None:
            self._report("goal_rejected", reason="odometry_unavailable")
            return GoalResponse.REJECT
        # Reserve the captured lease before the execute callback is scheduled.
        self._reserved = True
        self._accepted_lease = self._lease[0]
        return GoalResponse.ACCEPT

    async def _execute(self, handle):
        now = time.monotonic()
        pose = self._pose(now)
        token = self._accepted_lease
        if not self._authorized(now, token) or (self._geometry is None and pose is None):
            status = (RetreatStatus.AUTHORIZATION_LOST if not self._authorized(now, token)
                      else RetreatStatus.ODOM_UNAVAILABLE)
            try:
                if handle.is_cancel_requested:
                    status = RetreatStatus.CANCELED
                self._publish_velocity(0.0)
                return self._result(handle, status, 0.0)
            finally:
                self._reserved = False
        self._selected = None
        limits = self._limits(handle.request)
        finished = Future()
        self._limits_for_goal = limits
        self._started = now
        self._waiting_since = None
        self._wait_reason = ""
        self._motion_sent = False
        self._reselected = False
        retreat = None if self._geometry else PhysicalRetreat(limits, pose, now)
        self._action = (handle, retreat, token, finished)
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
        pose = self._pose(now)

        def finish(status, reason="", sample=None):
            self._publish_velocity(0.0)
            if retreat is not None:
                retreat.status = status
            self._report("rejected", sample, reason=reason or status.name.lower(),
                         detail=sample.detail if sample else status.value)
            finished.set_result(self._result(handle, status, now - self._started, detail=reason))

        def stationary_wait(reason, sample, when):
            self._publish_velocity(0.0)
            if self._waiting_since is None:
                self._waiting_since = when
            if reason != self._wait_reason:
                self._report("stationary_reacquire", sample, reason=reason, detail=sample.detail)
                self._wait_reason = reason
            return when - self._waiting_since < self.REACQUIRE_S

        if handle.is_cancel_requested:
            return finish(RetreatStatus.CANCELED)
        if not self._authorized(now, token):
            return finish(RetreatStatus.AUTHORIZATION_LOST)
        if now - self._started >= self._limits_for_goal.time_s:
            return finish(RetreatStatus.TIMEOUT)
        if self._selected in ("left", "right") and now - retreat.started >= retreat.time_s:
            return finish(RetreatStatus.TURN_TIMEOUT)
        if self._geometry:
            sample = self._clearance(now)
            reason = sample.reason
            if not reason and (not self._motion_sent or self._waiting_since is not None) and not self._stationary:
                reason = "waiting_for_stationary"
            if reason:
                if reason in self.TRANSIENT and stationary_wait(reason, sample, now):
                    return
                status = (RetreatStatus.ODOM_UNAVAILABLE if reason == "odometry_unavailable"
                          else RetreatStatus.CLEARANCE_LOST)
                return finish(status, reason, sample)
            pose = sample.pose
            if retreat is None:
                self._resume_if_waiting(sample)
                return self._select(handle, token, finished, sample, now)

        linear = retreat.step(now, pose, authorized=True)
        if self._selected and retreat.status == RetreatStatus.RUNNING and not self._maneuver_clear(sample.points, retreat):
            if not self._motion_sent and not self._reselected and self._stationary:
                self._reselected = True
                self._report("reselecting", sample, reason="swept_obstruction")
                return self._select(handle, token, finished, sample, now)
            return finish(RetreatStatus.CLEARANCE_LOST, "swept_obstruction", sample)
        if self._selected and linear and not self._motion_sent and (
                now - retreat.started < self.STATIONARY_PRECHECK_S
                or sample.scan_stamp_ns <= self._selection_scan_stamp):
            self._publish_velocity(0.0)
            return
        if self._selected and linear:
            if not self._authorized(time.monotonic(), token):
                return finish(RetreatStatus.AUTHORIZATION_LOST)
            current = self.get_clock().now().nanoseconds
            if not (0 <= current - sample.tf_stamp_ns < 150_000_000
                    and 0 <= current - sample.scan_stamp_ns < 300_000_000):
                if stationary_wait("stale_during_sweep", sample, time.monotonic()):
                    return
                return finish(RetreatStatus.CLEARANCE_LOST, "stale_during_sweep", sample)
        if self._selected:
            self._resume_if_waiting(sample)
        if self._selected in ("left", "right"):
            self._publish_velocity(0.0, linear)
        else:
            self._publish_velocity(linear)
        if retreat.status == RetreatStatus.RUNNING:
            self._motion_sent |= bool(linear)
            handle.publish_feedback(BackUp.Feedback(distance_traveled=retreat.distance_m))
        else:
            if retreat.status in (RetreatStatus.SUCCEEDED, RetreatStatus.TURN_SUCCEEDED):
                yaw = (math.copysign(retreat.progress_rad, retreat.angle)
                       if retreat.status == RetreatStatus.TURN_SUCCEEDED else 0.0)
                self._report("succeeded", sample if self._selected else None,
                             distance_m=retreat.distance_m, yaw_rad=yaw)
            finished.set_result(self._result(handle, retreat.status, now - self._started))

    def _resume_if_waiting(self, sample):
        if self._waiting_since is not None:
            self._report("reacquired", sample)
            self._waiting_since = None
            self._wait_reason = ""

    def _select(self, handle, token, finished, sample, now):
        self._publish_velocity(0.0)
        limits = self._limits_for_goal
        choice, detail = self._choose(sample.points, limits)
        if choice is None:
            self._report("rejected", sample, reason="no_safe_maneuver", detail=detail)
            finished.set_result(self._result(handle, RetreatStatus.CLEARANCE_LOST, now - self._started,
                                             detail=f"no_safe_maneuver: {detail}"))
            return
        self._selected = choice.kind
        self._selection_scan_stamp = sample.scan_stamp_ns
        retreat = (PhysicalRetreat(RetreatLimits(choice.extent, limits.speed_mps, limits.time_s), sample.pose, now)
                   if choice.kind == "reverse" else PhysicalTurn(choice.extent, sample.pose, now, limits.time_s))
        self._action = (handle, retreat, token, finished)
        self._report("selected", sample, detail=f"extent={choice.extent:.3f}")
        self.get_logger().info(f"Geometry recovery selected {choice.kind} extent {choice.extent:.3f}")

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
        self.get_logger().info(f"Physical BackUp ended: {detail or status.value}")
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
