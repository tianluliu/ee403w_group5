"""Single physical Uno owner for command safety, encoder odometry and diagnostics."""

import json
import math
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
from lidar_robot.bridge import BridgeError, MotorBridge
from lidar_robot.clock import SystemClock
from lidar_robot.config import load_config
from lidar_robot.kinematics import Twist
from lidar_robot.motion_session import MotionSession
from lidar_robot.odometry import EncoderOdometry
from lidar_robot.transport import SerialTransport


class PhysicalBase(Node):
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
        self._sample = None
        self._status = None
        self._fault = None
        self._operator_hold = False
        self._last_command = None
        self._last_drive = None
        self._fresh_after_ns = self.get_clock().now().nanoseconds
        self._next_drive_ms = 0
        self._diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        fault_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._fault_pub = self.create_publisher(String, "/physical/base_fault", fault_qos)
        self._encoder_debug = self.create_publisher(String, "/physical/encoders", 10)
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

        transport = SerialTransport(cfg.serial.arduino_port, baud=cfg.serial.arduino_baud)
        self._bridge = MotorBridge(transport, cfg, self._bridge_clock, poll_ms=2)
        self._session = MotionSession(self._bridge)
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
            self._clear_commands()
            self._session.update(None)
            return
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

    def _clear_commands(self):
        self._last_command = None
        self._last_drive = None
        self._fresh_after_ns = self.get_clock().now().nanoseconds

    def _stop(self, _request, response):
        self._operator_hold = True
        self._clear_commands()
        response.success = self._session.inhibit()
        response.message = ("STOP sent, DISARM acknowledged" if response.success else
                            "DISARM unconfirmed; independent Uno deadlines remain active")
        return response

    def _prepare(self, _request, response):
        self._clear_commands()
        response.success = not self._fault and self._session.prepare()
        self._operator_hold = not response.success
        response.message = ("DISARM acknowledged; ready for a fresh motion command" if response.success else
                            "physical base inhibited or DISARM unconfirmed")
        return response

    def _prepare_autonomous(self, request, response):
        # An autonomous request cannot clear an operator stop or watchdog hold.
        if self._operator_hold:
            response.success = False
            response.message = "physical base is held; autonomous preparation refused"
            return response
        return self._prepare(request, response)

    def _revoke_autonomous(self, _request, response):
        # The explorer may abandon an unused preparation. Acknowledging DISARM
        # cannot clear an existing operator or watchdog hold.
        self._clear_commands()
        response.success = self._session.inhibit()
        if not response.success:
            self._operator_hold = True
        response.message = "DISARM acknowledged" if response.success else "DISARM unconfirmed"
        return response

    def _poll(self):
        if self._fault:
            return
        try:
            self._sample = self._bridge.read_encoders()
            stamp = self.get_clock().now()
            now = self._bridge_clock.now_ms()
            if self._odometry is not None:
                pose = self._odometry.update(self._sample, now)
                if pose is not None:
                    self._publish_odom(stamp.to_msg(), pose)
            if self._sample.state == protocol.STATE_ARMED and not self._session.active:
                raise BridgeError("unexpected armed Uno outside a physical motion session")
            if self._session.active and self._sample.state == protocol.STATE_DISARMED:
                self._latch_fault(BridgeError("Uno unexpectedly DISARMED during motion (check watchdog/link)"))
                return
            if self._motion and not self._operator_hold:
                self._drive_tick(now)
        except (BridgeError, ValueError) as exc:
            self._latch_fault(exc)

    def _drive_tick(self, now):
        command = self._current_command()
        if command is None and self._last_command is None and not self._session.active:
            # Explicit preparation may precede the first Nav2 message.
            return
        entering_zero = command == Twist() and self._last_drive != command
        if not self._session.active or command is None or entering_zero or now >= self._next_drive_ms:
            self._session.update(command, still_fresh=lambda: self._current_command() == command)
            self._last_drive = command
            self._next_drive_ms = now + self._cfg.limits.cmd_period_ms

    def _latch_fault(self, exc):
        self._fault = str(exc)
        self._operator_hold = True
        self._clear_commands()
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
        if not self._fault:
            try:
                self._status = self._bridge.stat()
                if self._status.fault == protocol.FAULT_LINK_TIMEOUT:
                    self._latch_fault(BridgeError("Uno watchdog reported LINK_TIMEOUT"))
            except BridgeError as exc:
                self._latch_fault(exc)
        payload = {
            "device": self._cfg.serial.arduino_port,
            "encoder_snapshot": asdict(self._sample),
            "odometry": asdict(self._odometry.pose) if self._odometry else None,
            "mcu_status": asdict(self._status),
            "serial_statistics": asdict(self._bridge.stats),
            "serial_last_error": self._bridge.last_error,
            "motion_enabled": self._motion,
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
