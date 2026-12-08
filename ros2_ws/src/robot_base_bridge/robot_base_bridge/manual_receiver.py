"""SSH-local manual intent receiver and steady-clock ROS command source."""

import fcntl
import json
import math
import os
import socket
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from lidar_robot.manual_speed import ManualSpeed
from lidar_robot.map_export import export_busy
from lidar_robot.manual_control import DEADMAN_S, LINK_DEADMAN_S, SOCKET_PATH, STOP_REASONS, TICK_S, ManualSession


class PowerMonitor:
    def __init__(self):
        self.sample = None
        self.done = threading.Event()
        threading.Thread(target=self._poll, daemon=True).start()

    def _poll(self):
        previous = None
        latched = False
        while not self.done.is_set():
            try:
                result = subprocess.check_output(["vcgencmd", "get_throttled"], timeout=0.4,
                                                 text=True, stderr=subprocess.DEVNULL)
                name, value = result.strip().split("=")
                if name != "throttled":
                    raise ValueError("unrecognized power status")
                flags = int(value, 16)
                history = bool(flags & 0x10000)
                latched |= bool(flags & 1) or (previous is False and history)
                previous = history
                self.sample = time.monotonic(), "Undervoltage detected" if latched else (
                    "OK (past undervoltage recorded)" if history else "OK")
            except (OSError, ValueError, subprocess.SubprocessError):
                self.sample = time.monotonic(), "Power telemetry unavailable"
            self.done.wait(0.5)

    def status(self, now):
        if self.sample and now - self.sample[0] < 1.2:
            return self.sample[1]
        return "Power telemetry unavailable"


def _stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class ManualReceiver(Node):
    def __init__(self, *, socket_path=SOCKET_PATH, power=None, parameter_overrides=None):
        super().__init__("manual_receiver", parameter_overrides=parameter_overrides)
        path = self.declare_parameter("manual_speed_profile", "").value
        commissioning = self.declare_parameter("speed_validation", False).value
        self.supervised = self.declare_parameter("supervised", False).value
        if self.supervised and commissioning:
            raise ValueError("supervised mode requires approved speeds")
        self.session = ManualSession(ManualSpeed.load(path, commissioning=commissioning) if path else None)
        self.power = power or PowerMonitor()
        self.socket_path = socket_path
        socket_path.parent.mkdir(mode=0o700, exist_ok=True)
        if socket_path.parent.stat().st_uid != os.getuid() or socket_path.parent.stat().st_mode & 0o077:
            raise ValueError("manual socket directory must be private to the Pi operator")
        self.lock = socket_path.with_suffix(".lock").open("a")
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        socket_path.unlink(missing_ok=True)
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.listener.bind(str(socket_path))
        socket_path.chmod(0o600)
        self.listener.listen(1)
        self.listener.setblocking(False)
        self.peer = None
        self.buffer = self.pending = b""
        self.pending_since = 0.0
        self.next_status = 0.0
        self.max_graph_ms = 0.0
        self.last_rejection_log = 0.0
        self.peer_stop = ""
        self.last_tick = time.monotonic()
        self.prepare_call = self.stop_call = None
        self.prepare_due = self.stop_due = 0.0
        self.stop_confirmed = True
        self.stop_after_pending = False
        self.prepared_after_ns = 0
        self.note = "Disarmed. Click Enable motors to prepare."
        self.route_ok = False
        self.fault = ""
        self.mcu = "Unknown"
        self.mcu_received = -math.inf
        self.disarm_ack_ns = 0
        self.collision = "No collision zone reported"
        self.published = self.safe_command = (0.0, 0.0)
        self.safe_at = -math.inf
        self.scan = self.odom = self.advisory_scan = None
        self.output = self.create_publisher(TwistStamped, "/cmd_vel_nav", 1)
        self.prepare = self.create_client(Trigger, "/physical_base/prepare_motion")
        self.stop = self.create_client(Trigger, "/physical_base/stop")
        self.lifecycle = {self.create_client(GetState, f"/{name}/get_state"): None
                          for name in ("velocity_smoother", "collision_monitor")}
        self.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._odom, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/cmd_vel", self._safe_command, 1)
        self.create_subscription(CollisionMonitorState, "/collision_monitor_state", self._collision, 10)
        self.create_subscription(String, "/physical/encoders", self._encoders, 1)
        self.create_subscription(String, "/physical/base_fault", self._fault,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(TICK_S, self._tick, clock=self.clock)
        self.route_done = threading.Event()
        self.route_worker = threading.Thread(target=self._poll_route, daemon=True)
        self.route_worker.start()
        if self.supervised:
            self.get_logger().warning("SUPERVISED MANUAL: obstacle warnings only; operator steers and stops")
        self.get_logger().info("Manual receiver ready for an authenticated SSH connection")

    def _scan(self, msg):
        if msg.header.frame_id == "laser" and msg.ranges:
            self.scan = msg.header.stamp, time.monotonic()
            if self.supervised:
                self.advisory_scan = msg
        else:
            self.scan = self.advisory_scan = None

    def _odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        if (msg.header.frame_id == "odom" and msg.child_frame_id == "base_link"
                and all(map(math.isfinite, (pose.position.x, pose.position.y, q.z, q.w)))
                and 0.999 <= math.hypot(q.z, q.w) <= 1.001):
            now = time.monotonic()
            if self.odom and self.session.state != "disarmed":
                previous_stamp, received = self.odom
                delta = (_stamp_ns(msg.header.stamp) - _stamp_ns(previous_stamp)) / 10**9
                if not 0 < delta < DEADMAN_S or now - received >= DEADMAN_S:
                    self._halt("Encoder odometry gap. Enable again after inspection.")
            self.odom = (msg.header.stamp, now)
        else:
            self.odom = None

    def _safe_command(self, msg):
        self.safe_command = msg.twist.linear.x, msg.twist.angular.z
        self.safe_at = time.monotonic()

    def _collision(self, msg):
        self.collision = msg.polygon_name or "Clear"
        if self.collision == "invalid source" and any(self.published):
            self._halt("Collision Monitor scan or TF unavailable")

    def _fault(self, msg):
        self.fault = msg.data

    def _encoders(self, msg):
        data = json.loads(msg.data)
        stamp = data.get("diagnostic_stamp_ns", 0)
        if stamp >= self.disarm_ack_ns:
            self.mcu = (data.get("mcu_status") or data["encoder_snapshot"])["state"]
            self.mcu_received = time.monotonic()
        if data.get("error"):
            self.fault = data["error"]
        if self.session.state == "enabled" and stamp >= self.prepared_after_ns:
            if data.get("encoder_hold"):
                self._halt("Base encoder reply hold")
            elif data.get("session_revoke_reason") == "stale_cmd_without_lease":
                self._halt("Base final velocity became stale")

    def _poll_route(self):
        while not self.route_done.is_set() and rclpy.ok(context=self.context):
            try:
                self._refresh_route()
            except RCLError:
                self.route_ok = False
            self.route_done.wait(0.25)

    def _refresh_route(self):
        began = time.monotonic()
        for client, pending in self.lifecycle.items():
            if pending is True:
                continue
            if pending is not None and pending.done():
                self.lifecycle[client] = True if pending.result().current_state.id == State.PRIMARY_STATE_ACTIVE else None
            elif pending is None and client.service_is_ready():
                self.lifecycle[client] = client.call_async(GetState.Request())
        expected = {
            "/cmd_vel_nav": "manual_receiver",
            "/cmd_vel_smoothed_raw": "velocity_smoother",
            "/cmd_vel_smoothed": "physical_twist_governor",
            "/cmd_vel": "collision_monitor",
        }
        self.route_ok = all(ready is True for ready in self.lifecycle.values()) and all(
            [(info.node_namespace, info.node_name) for info in self.get_publishers_info_by_topic(topic)]
            == [("/", name)] for topic, name in expected.items()
        )
        duration_ms = (time.monotonic() - began) * 1000
        self.max_graph_ms = max(self.max_graph_ms, duration_ms)
        if duration_ms >= 50:
            self.get_logger().warning(f"ROS route status queries took {duration_ms:.1f} ms", throttle_duration_sec=2.0)

    def _blocker(self, now):
        if self.fault:
            return self.fault
        power = self.power.status(now)
        if not power.startswith("OK"):
            return power
        if not self.route_ok:
            return "Waiting for the exclusive Collision Monitor command route"
        ros_now = self.get_clock().now().nanoseconds
        for sample, age, name in ((self.scan, 0.75, "scan"), (self.odom, DEADMAN_S, "odometry")):
            if sample:
                stamp, received = sample[:2]
                header_age = (ros_now - _stamp_ns(stamp)) / 10**9
                if 0 <= header_age < age and now - received < age:
                    continue
            return f"Fresh {name} unavailable"
        return ""

    def _publish(self, command=(0.0, 0.0)):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = command
        self.output.publish(msg)
        self.published = command

    def _send_stop(self):
        self.stop_confirmed = False
        if self.stop_call is None:
            self.stop_call = self.stop.call_async(Trigger.Request())
            self.stop_due = time.monotonic() + 1.0

    def _halt(self, reason, *, force=False):
        if self.session.state == "disarmed" and not force:
            if self.stop_call is not None or (self.stop_confirmed and self.prepare_call is None):
                return
        if self.stop_call is not None:
            if force:
                self.stop_after_pending = True
            return
        self.session.stop()
        self.note = reason
        self.next_status = 0.0
        self._publish()
        self._send_stop()

    def _disconnected(self, reason):
        if self.peer:
            self.peer.close()
            self.peer = None
        if self.session.state != "disarmed":
            self._halt(reason)
        else:
            self.get_logger().info(reason)

    def _service_results(self, now):
        if self.stop_call is not None and self.stop_call.done():
            response = self.stop_call.result()
            self.stop_call = None
            self.stop_confirmed = response.success
            self.note += " | " + response.message
            self.next_status = 0.0
            if response.success:
                self.mcu = "DISARMED"
                self.mcu_received = now
                self.disarm_ack_ns = self.get_clock().now().nanoseconds
            self.get_logger().info(self.note)
            if self.stop_after_pending:
                self.stop_after_pending = False
                self._send_stop()
        elif self.stop_call is not None and now >= self.stop_due:
            self.stop_call.cancel()
            self.stop_call = None
            self.note += " | DISARM unconfirmed"
            if self.stop_after_pending:
                self.stop_after_pending = False
                self._send_stop()
        if self.prepare_call is not None and self.prepare_call.done():
            response = self.prepare_call.result()
            self.prepare_call = None
            if (response.success and self.session.state == "preparing" and not self.session.expired(now)
                    and not self._blocker(now) and not export_busy(self.socket_path.parent) and self.peer is not None):
                self.session.state = "enabled"
                self.note = "Ready. Uno arms on a permitted nonzero command."
            else:
                # A late successful prepare can leave the base ready after STOP.
                self._halt("Preparation cancelled or refused: " + response.message,
                           force=response.success)
        elif self.prepare_call is not None and now >= self.prepare_due and self.session.state == "preparing":
            self._halt("Preparation timed out. Restart if DISARM cannot be confirmed.")

    def _handle(self, message, now):
        if self.session.state != "disarmed" and (reason := self._deadline_reason(now)):
            self._halt(reason)
        previous = self.session.rejection
        event = self.session.receive(message, now)
        if self.session.rejection and self.session.rejection != previous:
            if now - self.last_rejection_log >= 1.0 and (self.session.state != "disarmed" or not previous):
                self.last_rejection_log = now
                self.get_logger().warning(f"Manual heartbeat rejected: {self.session.rejection}")
        if event in STOP_REASONS:
            self.peer_stop = event
            self._halt(STOP_REASONS[event])
        elif event == "prepare":
            self.peer_stop = ""
            blocker = self._blocker(now)
            if not blocker and export_busy(self.socket_path.parent):
                blocker = "Map export in progress"
            if blocker or self.prepare_call or self.stop_call or not self.stop_confirmed or not self.prepare.service_is_ready():
                self.note = blocker or "Waiting for the base or confirmed DISARM"
                return
            self.session.state = "preparing"
            self.prepared_after_ns = self.get_clock().now().nanoseconds
            self.prepare_call = self.prepare.call_async(Trigger.Request())
            self.prepare_due = now + 1.0
            self.note = "Preparing at rest"

    def _proximity_advisory(self, now):
        scan = self.advisory_scan
        if scan is None or self.scan is None or now - self.scan[1] >= 0.75:
            return ""
        nearest = min((distance for distance in scan.ranges
                       if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max),
                      default=math.inf)
        return f"Obstacle nearby ({nearest:.2f} m from LiDAR). Steer clear." if nearest <= 0.60 else ""

    def _status(self, now):
        command = self.published
        safe = self.safe_command if now - self.safe_at < DEADMAN_S else (0.0, 0.0)
        collision = self.collision
        if collision == "VelocityPolygonHardStop":
            collision = "Obstacle HardStop"
        elif collision == "FootprintApproach":
            collision = "Obstacle approach protection"
        elif collision == "invalid source":
            collision = "Collision Monitor scan or TF unavailable"
        elif any(safe):
            collision = "Clear"
        elif any(command):
            collision = "Safety output held at zero"
        return {
            "state": self.session.state, "mcu": self.mcu if now - self.mcu_received < 2 else "Unknown",
            "command": command, "safe_command": safe,
            "note": ("Holding zero until fresh operator input arrives"
                     if self.session.state == "enabled" and self.session.resume_after > -math.inf else self.note),
            "collision": collision,
            "fault": self.fault, "manual_mode": "supervised" if self.supervised else "protected",
            "advisory": self._proximity_advisory(now) if self.supervised else "",
            "power": self.power.status(now), "blocker": self._blocker(now),
        }

    def _exchange(self, now):
        if self.peer is None:
            try:
                self.peer, _ = self.listener.accept()
                self.peer.setblocking(False)
            except BlockingIOError:
                return
            self.buffer = self.pending = b""
            self.peer_stop = ""
            self.next_status = 0.0
        try:
            try:
                chunk = self.peer.recv(4096)
            except BlockingIOError:
                chunk = None
            if chunk == b"":
                suffix = f" after {STOP_REASONS[self.peer_stop]}" if self.peer_stop else " without GUI disconnect message"
                self._disconnected("SSH relay EOF" + suffix)
                return
            if chunk:
                self.buffer += chunk
                while b"\n" in self.buffer:
                    line, self.buffer = self.buffer.split(b"\n", 1)
                    if len(line) > 256:
                        raise ValueError("oversize manual frame")
                    self._handle(json.loads(line), time.monotonic())
                if len(self.buffer) > 256:
                    raise ValueError("unterminated manual frame")
            if self.pending and now - self.pending_since >= LINK_DEADMAN_S:
                self._disconnected("SSH relay telemetry pipe backpressure for 350 ms")
                return
            if not self.pending:
                stamp = time.monotonic()
                packet = {"token": self.session.challenge(stamp)}
                if now >= self.next_status:
                    self.next_status = now + 0.25
                    packet["status"] = self._status(stamp)
                self.pending = (json.dumps(packet) + "\n").encode()
                self.pending_since = stamp
            if self.pending:
                try:
                    self.pending = self.pending[self.peer.send(self.pending):]
                except BlockingIOError:
                    pass
        except OSError as exc:
            self._disconnected(f"SSH relay local socket I/O failed (errno {exc.errno}): {exc.strerror}")
        except ValueError as exc:
            self._disconnected(f"Manual protocol frame rejected: {exc}")

    def _deadline_reason(self, now):
        gap_ms = (now - self.last_tick) * 1000
        if gap_ms >= DEADMAN_S * 1000:
            return f"Pi velocity publisher gap {gap_ms:.1f} ms (max route status query {self.max_graph_ms:.1f} ms)"
        if self.session.expired(now):
            age_ms = (now - self.session.last) * 1000 if self.session.last is not None else math.inf
            detail = self.session.rejection or "no fresh challenge reply"
            return (f"Manual link deadline expired: {detail}; last accepted {age_ms:.1f} ms ago, "
                    f"last round trip {self.session.challenge_age_ms} ms")
        return ""

    def _tick(self):
        now = time.monotonic()
        if self.session.state != "disarmed":
            reason = self._deadline_reason(now) or self._blocker(now)
            if reason:
                self._halt(reason)
                self.last_tick = time.monotonic()
                return
        self._service_results(now)
        self._exchange(now)
        now = time.monotonic()
        if self.session.state != "disarmed":
            reason = self._deadline_reason(now)
            if reason:
                self._halt(reason)
            else:
                command = self.session.command(now)
                if any(command) and self.collision == "invalid source":
                    self._halt("Collision Monitor scan or TF unavailable")
                else:
                    self._publish(command)
        self.last_tick = now

    def destroy_node(self):
        self.route_done.set()
        self.route_worker.join(timeout=0.3)
        if self.peer:
            self.peer.close()
        self.listener.close()
        self.socket_path.unlink(missing_ok=True)
        self.lock.close()
        self.power.done.set()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = ManualReceiver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
