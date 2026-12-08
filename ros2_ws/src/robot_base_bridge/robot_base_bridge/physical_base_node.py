"""Single physical Uno owner for command safety, encoder odometry and diagnostics."""

import json
import math
import os
from collections import deque
from dataclasses import asdict

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from lidar_robot import protocol
from lidar_robot.autonomous_lease import AutonomousLease
from lidar_robot.bridge import BridgeError, EncoderTimeout, MotorBridge
from lidar_robot.clock import SystemClock
from lidar_robot.config import load_config
from lidar_robot.kinematics import Twist, WheelSpeeds
from lidar_robot.manual_speed import ManualSpeed
from lidar_robot.motion_session import MotionSession
from lidar_robot.odometry import EncoderOdometry
from lidar_robot.transport import SerialTransport
from lidar_robot.wheel_feedback import FEEDBACK_PROFILE, WheelFeedback


class PhysicalBase(Node):
    # One quiet miss permits one immediate read-only retry after STOP. The deadline includes
    # the unsuccessful request, STOP, and the returning ENC transaction.
    ENCODER_RECOVERY_MS = 150

    def __init__(self):
        super().__init__("physical_base")
        path = self.declare_parameter("config_path", "").value
        cfg = load_config(path)
        cfg.require_complete("firmware")
        raw_only = self.declare_parameter("raw_encoders_only", False).value
        if cfg.encoders.present != "yes":
            raise ValueError("physical integration requires encoders.present = 'yes'")
        self._odometry = None if raw_only else EncoderOdometry(cfg)
        motion = self.declare_parameter("enable_motion", False).value
        if motion:
            if raw_only or not cfg.safety.motors_enabled:
                raise ValueError("motion requires calibrated odometry and safety.motors_enabled")
            cfg.require_complete("physical_drive")
        self._motion = motion
        self._cfg = cfg
        self._bridge_clock = SystemClock()
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self._encoder_hold_since_ms = None
        self._encoder_timeouts = 0
        self._encoder_retry_ms = None
        self._last_encoder_poll_ms = None
        self._encoder_poll_gap_ms = None
        self._max_encoder_poll_gap_ms = 0
        self._encoder_request_ms = None
        self._max_encoder_request_ms = 0
        self._last_odom_ms = None
        self._sample = None
        self._status = None
        self._fault = None
        self._operator_hold = False
        self._lease = AutonomousLease()
        self._session_revoke_reason = None
        self._zero_due_to_stale_cmd = False
        self._last_command = None
        self._last_drive = None
        self._fresh_after_ns = self.get_clock().now().nanoseconds
        self._next_drive_ms = 0
        self._diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        fault_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._fault_pub = self.create_publisher(String, "/physical/base_fault", fault_qos)
        self._encoder_debug = self.create_publisher(String, "/physical/encoders", 10)
        self._motion_trace = None
        if os.environ.get("EE403W_PHYSICAL_MOTION_TRACE") == "1":
            self._motion_trace = self.create_publisher(
                String, "/physical/motion_trace",
                QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT))
        self._stop_service = self.create_service(Trigger, "~/stop", self._stop)
        if self._odometry is not None:
            self._odom_pub = self.create_publisher(Odometry, "/odom", 10)
            self._tf = TransformBroadcaster(self)
        if self._motion:
            self._prepare_service = self.create_service(Trigger, "~/prepare_motion", self._prepare)
            self._autonomous_prepare_service = self.create_service(
                Trigger, "~/prepare_autonomous_motion", self._prepare_autonomous)
            self._revoke_service = self.create_service(
                Trigger, "~/revoke_autonomous_motion", self._revoke_autonomous)
            self._subscriber = self.create_subscription(TwistStamped, "/cmd_vel", self._on_command, 1)
            self._keepalive_sub = self.create_subscription(
                String, "/physical/autonomous_keepalive", self._on_keepalive, 1)

        transport = SerialTransport(cfg.serial.arduino_port, baud=cfg.serial.arduino_baud)
        self._bridge = MotorBridge(transport, cfg, self._bridge_clock, poll_ms=2)
        speed_path = os.environ.get("EE403W_INTERNAL_MANUAL_SPEED_FILE", "")
        speed = (ManualSpeed.load(speed_path, commissioning=os.environ.get("EE403W_INTERNAL_SPEED_VALIDATION") == "true")
                 if speed_path else None)
        self._wheel_feedback = (WheelFeedback(cfg, speed=speed) if self._motion
                                and os.environ.get("EE403W_WHEEL_FEEDBACK") == "1" else None)
        self._governed_turns = deque(maxlen=8)
        if self._wheel_feedback is not None:
            self.create_subscription(TwistStamped, "/cmd_vel_smoothed", self._on_governed_command, 8)
        self._session = MotionSession(
            self._bridge, drive=self._send_feedback_drive if self._wheel_feedback else None)
        try:
            info = self._bridge.connect()
            if not self._session.inhibit():
                raise BridgeError("Uno did not acknowledge DISARM on startup")
            self._status = self._bridge.stat()
            self._sample = self._bridge.read_encoders()  # checks firmware capability at startup
            self.get_logger().info(f"Uno {info.fw_id}, caps={info.caps:02X}, {self._sample.state}")
        except BaseException:
            self._bridge.close()
            raise
        self._poll_timer = self.create_timer(0.033, self._poll, clock=self._steady)
        self._diagnostic_timer = self.create_timer(1.0, self._publish_diagnostics, clock=self._steady)

    def _on_governed_command(self, msg):
        # This upstream sample can only permit the existing turn assist.
        # Final velocity and arming still come through Collision Monitor.
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.twist.linear.x == 0.0 and stamp > self._fresh_after_ns:
            self._governed_turns.append((stamp, msg.twist.angular.z))

    def _on_command(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        now_ns = self.get_clock().now().nanoseconds
        if stamp_ns <= self._fresh_after_ns:
            return
        previous = self._last_command
        if previous and stamp_ns < previous[1]:
            return
        v, w = msg.twist.linear.x, msg.twist.angular.z
        unused = (msg.twist.linear.y, msg.twist.linear.z, msg.twist.angular.x, msg.twist.angular.y)
        if (msg.header.frame_id not in ("", "base_link") or now_ns < stamp_ns
                or not math.isfinite(v) or not math.isfinite(w) or any(unused)):
            # Reject now so a subsequent valid message cannot overwrite the fault
            # before the next control poll.
            self._invalidate_authorization("invalid_cmd_vel", preserve_hold=True)
            self._session.update(None)
            return
        if self._encoder_hold_since_ms is None:
            self._last_command = (Twist(v, w), stamp_ns, self._bridge_clock.now_ms())

    def _current_command(self):
        if self._last_command is None:
            return None
        twist, stamp_ns, arrival = self._last_command
        timeout = self._cfg.limits.cmd_ttl_ms
        ros_age_ns = self.get_clock().now().nanoseconds - stamp_ns
        if 0 <= ros_age_ns < timeout * 1_000_000 and self._bridge_clock.now_ms() - arrival < timeout:
            return twist
        return None

    def _send_feedback_drive(self, command):
        now = self._bridge_clock.now_ms()
        if command != Twist() and (self._last_odom_ms is None or
                                   now - self._last_odom_ms >= self.ENCODER_RECOVERY_MS):
            raise BridgeError("wheel feedback encoder sample is stale")
        pose = self._odometry.pose
        unchanged_turn = (command.linear == 0.0 and self._last_command is not None
                          and (self._last_command[1], command.angular) in self._governed_turns)
        drive = self._wheel_feedback.compute(
            command, WheelSpeeds(pose.left_mps, pose.right_mps), now, allow_startup_assist=unchanged_turn)
        return self._bridge.send_drive(drive)

    def _clear_commands(self):
        feedback = getattr(self, "_wheel_feedback", None)
        if feedback is not None:
            feedback.reset()
        self._last_command = None
        self._last_drive = None
        self._fresh_after_ns = self.get_clock().now().nanoseconds

    def _invalidate_authorization(self, reason, *, preserve_hold=False):
        self._lease.clear()
        if not (preserve_hold and self._operator_hold and self._session_revoke_reason):
            self._session_revoke_reason = reason
        self._zero_due_to_stale_cmd = False
        self._clear_commands()

    def _on_keepalive(self, message):
        if not self._operator_hold and not self._fault:
            self._lease.renew(message.data, self._bridge_clock.now_ms())

    def _lease_valid(self):
        return self._lease.valid(self._bridge_clock.now_ms())

    def _stop(self, _request, response):
        self._invalidate_authorization("operator_stop", preserve_hold=True)
        self._operator_hold = True
        response.success = self._session.inhibit()
        response.message = ("STOP sent, DISARM acknowledged" if response.success else
                            "DISARM unconfirmed; independent Uno deadlines remain active")
        return response

    def _prepare(self, _request, response):
        self._invalidate_authorization("new_preparation")
        response.success = not self._fault and self._session.prepare()
        self._operator_hold = not response.success
        response.message = ("DISARM acknowledged; ready for a fresh motion command" if response.success else
                            "physical base inhibited or DISARM unconfirmed")
        return response

    def _prepare_autonomous(self, request, response):
        # An autonomous request cannot clear an operator stop or watchdog hold.
        if self._operator_hold or self._expire_autonomous_lease(self._bridge_clock.now_ms()):
            response.success = False
            response.message = "physical base is held; autonomous preparation refused"
            return response
        self._prepare(request, response)
        if response.success:
            # Trigger's successful response carries the opaque goal lease ID.
            response.message = self._lease.start(self._bridge_clock.now_ms())
        return response

    def _revoke_autonomous(self, _request, response):
        # The explorer may abandon an unused preparation. Acknowledging DISARM
        # cannot clear an existing operator or watchdog hold.
        self._invalidate_authorization("autonomous_goal_revoked", preserve_hold=True)
        response.success = self._session.inhibit()
        if not response.success:
            self._operator_hold = True
        response.message = "DISARM acknowledged" if response.success else "DISARM unconfirmed"
        return response

    def _poll(self):
        if self._fault:
            return
        try:
            started = self._bridge_clock.now_ms()
            if self._last_encoder_poll_ms is not None:
                self._encoder_poll_gap_ms = started - self._last_encoder_poll_ms
                self._max_encoder_poll_gap_ms = max(
                    self._max_encoder_poll_gap_ms, self._encoder_poll_gap_ms)
            self._last_encoder_poll_ms = started
            try:
                try:
                    sample = self._bridge.read_encoders()
                finally:
                    self._encoder_request_ms = self._bridge_clock.now_ms() - started
                    self._max_encoder_request_ms = max(self._max_encoder_request_ms, self._encoder_request_ms)
            except EncoderTimeout as exc:
                self._hold_for_encoder_timeout(exc, started)
                if not self._fault:
                    deadline = started + self.ENCODER_RECOVERY_MS
                    retry_started = self._bridge_clock.now_ms()
                    try:
                        sample = self._bridge.read_encoders(deadline_ms=deadline)
                    except EncoderTimeout as retry:
                        self._encoder_timeouts += 1
                        if self._bridge_clock.now_ms() >= deadline:
                            raise BridgeError("ENC recovery exceeded its deadline") from retry
                        raise BridgeError("consecutive ENC requests timed out") from retry
                    finally:
                        self._encoder_retry_ms = self._bridge_clock.now_ms() - retry_started
                else:
                    return

            stamp = self.get_clock().now()
            now = self._bridge_clock.now_ms()
            held_since = self._encoder_hold_since_ms
            if held_since is not None and now - held_since >= self.ENCODER_RECOVERY_MS:
                raise BridgeError("ENC recovery exceeded its deadline")
            if sample.state == protocol.STATE_ARMED and not self._session.active:
                raise BridgeError("unexpected armed Uno outside a physical motion session")
            if self._session.active and sample.state == protocol.STATE_DISARMED:
                raise BridgeError("Uno unexpectedly DISARMED during motion (check watchdog/link)")
            feedback = getattr(self, "_wheel_feedback", None)
            gap_hold = bool(feedback and self._session.active and self._last_odom_ms is not None
                            and now - self._last_odom_ms >= self.ENCODER_RECOVERY_MS)
            if gap_hold:
                self._clear_commands()
                if not self._bridge.stop(attempts=1) or self._bridge.mcu_state != protocol.STATE_ARMED:
                    raise BridgeError("encoder sample gap STOP was not confirmed")
                self.get_logger().warning("Encoder sample gap; waiting for fresh velocity after STOP")
            pose = None
            if self._odometry is not None:
                pose = self._odometry.update(sample, now)
                if pose is None:
                    if self._motion:
                        raise BridgeError("ENC sample did not advance odometry")
                    return
                self._publish_odom(stamp.to_msg(), pose)
                self._last_odom_ms = now
            self._sample = sample
            if held_since is not None:
                self._clear_commands()
                self._encoder_hold_since_ms = None
                self.get_logger().info("ENC telemetry recovered; waiting for fresh velocity")
                self._expire_autonomous_lease(now)
                return
            if gap_hold:
                self._expire_autonomous_lease(now)
                return
            drive = None
            if self._motion and not self._operator_hold:
                drive = self._drive_tick(now)
            trace = getattr(self, "_motion_trace", None)
            if trace is not None and trace.get_subscription_count() > 0:
                self._publish_motion_trace(stamp.nanoseconds, pose, drive)
        except (BridgeError, ValueError) as exc:
            self._latch_fault(exc)

    def _hold_for_encoder_timeout(self, exc, started):
        self._encoder_timeouts += 1
        self._encoder_hold_since_ms = started
        self._clear_commands()
        now = self._bridge_clock.now_ms()
        if self._expire_autonomous_lease(now):
            return
        if self._session.active:
            if not self._bridge.stop(attempts=1) or self._bridge.mcu_state != protocol.STATE_ARMED:
                raise BridgeError("encoder hold STOP not confirmed with Uno still ARMED") from exc
        if self._bridge_clock.now_ms() - started >= self.ENCODER_RECOVERY_MS:
            raise BridgeError("encoder hold exceeded its deadline") from exc
        self.get_logger().warning("ENC reply missed; holding zero until fresh telemetry")

    def _expire_autonomous_lease(self, now):
        if not self._lease.expired(now):
            return False
        self._operator_hold = True
        self._invalidate_authorization("autonomous_lease_expired")
        if self._session.inhibit():
            self.get_logger().warning("Autonomous lease expired; STOP/DISARM and operator hold")
        else:
            self._latch_fault(BridgeError("autonomous lease expired and STOP/DISARM was unconfirmed"))
        return True

    def _drive_tick(self, now):
        if self._expire_autonomous_lease(now):
            return
        lease_valid = self._lease.valid(now)
        if self._lease.token is not None and not lease_valid:
            return

        command = self._current_command()
        if lease_valid and not self._session.active and command is None:
            return
        self._zero_due_to_stale_cmd = lease_valid and self._session.active and command is None
        if self._zero_due_to_stale_cmd:
            command = Twist()
        if command is None and self._last_command is None and not self._session.active:
            # Explicit preparation may precede the first Nav2 message.
            return
        feedback = getattr(self, "_wheel_feedback", None)
        operating = (feedback.operating_command(command)
                     if feedback is not None and command is not None else command)
        if not self._session.active and operating == Twist() and command != operating:
            return
        entering_zero = operating == Twist() and self._last_drive != operating
        if not self._session.active or command is None or entering_zero or now >= self._next_drive_ms:
            if command is None and (self._session.ready or self._session.active):
                self._session_revoke_reason = "stale_cmd_without_lease"
                self.get_logger().warning("Final velocity expired; stopping and disarming the base")
            drive = self._session.update(
                command,
                still_fresh=lambda: (
                    (self._lease.token is None or self._lease_valid())
                    and (command == Twist() or self._odometry is None or (
                        self._bridge_clock.now_ms() - self._last_odom_ms < self.ENCODER_RECOVERY_MS))
                    and (self._current_command() == command or self._zero_due_to_stale_cmd)
                ),
                allow_stale_zero=self._lease_valid,
            )
            self._last_drive = operating
            self._next_drive_ms = now + self._cfg.limits.cmd_period_ms
            return drive
        return None

    def _drive_control_name(self):
        return FEEDBACK_PROFILE if getattr(self, "_wheel_feedback", None) is not None else "open-loop"

    def _publish_motion_trace(self, encoder_stamp_ns, pose, drive):
        last = self._last_command
        feedback = self._wheel_feedback
        self._motion_trace.publish(String(data=json.dumps({
            "encoder_stamp_ns": encoder_stamp_ns,
            "trace_stamp_ns": self.get_clock().now().nanoseconds,
            "drive_control": self._drive_control_name(),
            "encoder": asdict(self._sample),
            "odometry": asdict(pose) if pose is not None else None,
            "acknowledged_drive": asdict(drive) if drive is not None else None,
            "acknowledged_wire_duty": self._bridge.last_acknowledged_drive if drive is not None else None,
            "startup_assist_applied": bool(drive is not None and feedback and feedback.assist_applied),
            "last_input_stamp_ns": last[1] if last is not None else None,
            "last_input_age_ms": self._bridge_clock.now_ms() - last[2] if last is not None else None,
            "lease_active": self._lease_valid(),
            "session_active": self._session.active,
            "session_ready": self._session.ready,
            "operator_hold": self._operator_hold,
            "stale_command_zero": self._zero_due_to_stale_cmd,
            "encoder_request_ms": self._encoder_request_ms,
            "encoder_retry_ms": self._encoder_retry_ms,
            "encoder_poll_gap_ms": self._encoder_poll_gap_ms,
        })))

    def _latch_fault(self, exc):
        self._fault = str(exc)
        self._operator_hold = True
        self._invalidate_authorization(self._fault)
        self._session.inhibit()
        self._fault_pub.publish(String(data=self._fault))
        self.get_logger().error(f"{exc}. Physical base inhibited; restart after inspection.")

    def _publish_odom(self, stamp, pose):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        msg.twist.twist.linear.x = pose.linear_mps
        msg.twist.twist.angular.z = pose.angular_rps
        self._odom_pub.publish(msg)

        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y
        transform.transform.rotation = msg.pose.pose.orientation
        self._tf.sendTransform(transform)

    def _publish_diagnostics(self):
        diagnostic_stamp = self.get_clock().now().nanoseconds
        if not self._fault:
            try:
                self._status = self._bridge.stat()
                if self._status.fault == protocol.FAULT_LINK_TIMEOUT:
                    self._latch_fault(BridgeError("Uno watchdog reported LINK_TIMEOUT"))
            except BridgeError as exc:
                self._latch_fault(exc)
        now = self._bridge_clock.now_ms()
        last_twist = self._last_command[0] if self._last_command else None
        cmd_age = None
        if self._last_command is not None:
            _, stamp_ns, arrival_ms = self._last_command
            cmd_age = max(now - arrival_ms, (self.get_clock().now().nanoseconds - stamp_ns) / 1e6)
        payload = {
            "autonomous_lease_active": self._lease.valid(now),
            "autonomous_lease_age_ms": self._lease.age_ms(now),
            "last_cmd_age_ms": cmd_age,
            "last_cmd_linear": last_twist.linear if last_twist is not None else None,
            "last_cmd_angular": last_twist.angular if last_twist is not None else None,
            "zero_due_to_stale_cmd": self._zero_due_to_stale_cmd,
            "session_revoke_reason": self._session_revoke_reason,
            "diagnostic_stamp_ns": diagnostic_stamp,
            "device": self._cfg.serial.arduino_port,
            "encoder_snapshot": asdict(self._sample),
            "encoder_hold": self._encoder_hold_since_ms is not None,
            "encoder_timeouts": self._encoder_timeouts,
            "encoder_request_ms": self._encoder_request_ms,
            "encoder_retry_ms": self._encoder_retry_ms,
            "max_encoder_request_ms": self._max_encoder_request_ms,
            "encoder_poll_gap_ms": self._encoder_poll_gap_ms,
            "max_encoder_poll_gap_ms": self._max_encoder_poll_gap_ms,
            "last_odom_age_ms": None if self._last_odom_ms is None else now - self._last_odom_ms,
            "odometry": asdict(self._odometry.pose) if self._odometry else None,
            "mcu_status": asdict(self._status),
            "serial_statistics": asdict(self._bridge.stats),
            "serial_last_error": self._bridge.last_error,
            "motion_enabled": self._motion,
            "drive_control": self._drive_control_name(),
            "motion_session_active": self._session.active,
            "operator_hold": self._operator_hold,
            "error": self._fault,
        }
        self._encoder_debug.publish(String(data=json.dumps(payload)))
        status = DiagnosticStatus(
            name="physical_base: Uno link", hardware_id=self._cfg.serial.arduino_port,
            level=DiagnosticStatus.ERROR if self._fault else (
                DiagnosticStatus.WARN if self._status.fault != protocol.FAULT_NONE else DiagnosticStatus.OK),
            message=self._fault or self._status.fault,
            values=[KeyValue(key=key, value=json.dumps(value)) for key, value in payload.items()],
        )
        array = DiagnosticArray(status=[status])
        array.header.stamp = self.get_clock().now().to_msg()
        self._diag.publish(array)

    def shutdown_link(self):
        self._bridge.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PhysicalBase()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown_link()
            node.destroy_node()
        rclpy.try_shutdown()
