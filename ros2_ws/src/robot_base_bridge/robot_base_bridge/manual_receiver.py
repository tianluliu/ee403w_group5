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
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from lidar_robot.manual_control import CHALLENGE_S, DEADMAN_S, SOCKET_PATH, TICK_S, ManualSession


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
    def __init__(self, *, socket_path=SOCKET_PATH, power=None):
        super().__init__("manual_receiver")
        self.session = ManualSession()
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
        self.buffer = b""
        self.next_challenge = self.next_status = self.next_route = 0.0
        self.last_tick = time.monotonic()
        self.prepare_call = self.stop_call = None
        self.prepare_due = self.stop_due = 0.0
        self.stop_confirmed = True
        self.note = "Disarmed. Click Enable motors to prepare."
        self.route_ok = False
        self.fault = ""
        self.mcu = "Unknown"
        self.mcu_received = -math.inf
        self.collision = "No collision zone reported"
        self.scan = self.odom = None
        self.output = self.create_publisher(TwistStamped, "/cmd_vel_nav", 1)
        self.prepare = self.create_client(Trigger, "/physical_base/prepare_motion")
        self.stop = self.create_client(Trigger, "/physical_base/stop")
        self.lifecycle = {self.create_client(GetState, f"/{name}/get_state"): None
                          for name in ("velocity_smoother", "collision_monitor")}
        self.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._odom, qos_profile_sensor_data)
        self.create_subscription(CollisionMonitorState, "/collision_monitor_state", self._collision, 10)
        self.create_subscription(String, "/physical/encoders", self._encoders, 1)
        self.create_subscription(String, "/physical/base_fault", self._fault,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(TICK_S, self._tick, clock=self.clock)
        self.get_logger().info("Manual receiver ready for an authenticated SSH connection")

    def _scan(self, msg):
        if msg.header.frame_id == "laser" and msg.ranges:
            self.scan = msg.header.stamp, time.monotonic()
        else:
            self.scan = None

    def _odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        if (msg.header.frame_id == "odom" and msg.child_frame_id == "base_link"
                and all(map(math.isfinite, (pose.position.x, pose.position.y, q.z, q.w)))
                and 0.999 <= math.hypot(q.z, q.w) <= 1.001):
            now = time.monotonic()
            if self.odom and self.session.state != "disarmed":
                previous_stamp, received, _ = self.odom
                delta = (_stamp_ns(msg.header.stamp) - _stamp_ns(previous_stamp)) / 10**9
                if not 0 < delta < DEADMAN_S or now - received >= DEADMAN_S:
                    self._halt("Encoder odometry gap. Enable again after inspection.")
            self.odom = (msg.header.stamp, now,
                         [pose.position.x, pose.position.y, math.atan2(2*q.w*q.z, 1 - 2*q.z*q.z)])
        else:
            self.odom = None

    def _collision(self, msg):
        self.collision = msg.polygon_name or "Clear"

    def _fault(self, msg):
        self.fault = msg.data

    def _encoders(self, msg):
        data = json.loads(msg.data)
        self.mcu = data["encoder_snapshot"]["state"]
        self.mcu_received = time.monotonic()
        if data.get("error"):
            self.fault = data["error"]
        if (self.session.state == "enabled" and
                (data.get("encoder_hold") or data.get("session_revoke_reason") == "stale_cmd_without_lease")):
            self._halt("Base reported a command or encoder freshness hold")

    def _refresh_route(self):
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

    def _send_stop(self):
        self.stop_confirmed = False
        if self.stop_call is None and self.stop.service_is_ready():
            self.stop_call = self.stop.call_async(Trigger.Request())
            self.stop_due = time.monotonic() + 1.0

    def _halt(self, reason):
        self.session.stop()
        self.note = reason
        self._publish()
        self._send_stop()

    def _disconnected(self, reason):
        if self.peer:
            self.peer.close()
            self.peer = None
        self._halt(reason)

    def _service_results(self, now):
        if self.stop_call is not None and self.stop_call.done():
            response = self.stop_call.result()
            self.stop_call = None
            self.stop_confirmed = response.success
            self.note += " | " + response.message
            if response.success:
                self.mcu = "DISARMED"
            self.get_logger().info(self.note)
        elif self.stop_call is not None and now >= self.stop_due:
            self.stop_call.cancel()
            self.stop_call = None
            self.note += " | DISARM unconfirmed"
        if self.prepare_call is not None and self.prepare_call.done():
            response = self.prepare_call.result()
            self.prepare_call = None
            if (response.success and self.session.state == "preparing" and not self.session.expired(now)
                    and not self._blocker(now) and self.peer is not None):
                self.session.state = "enabled"
                self.note = "Ready. Uno arms on a permitted nonzero command."
            else:
                # A late prepare may have completed after a STOP request.
                self._halt("Preparation cancelled or refused: " + response.message)
        elif self.prepare_call is not None and now >= self.prepare_due and self.session.state == "preparing":
            self._halt("Preparation timed out. Restart if DISARM cannot be confirmed.")

    def _handle(self, message, now):
        event = self.session.receive(message, now)
        if event == "stop":
            self._halt("Operator STOP")
        elif event == "prepare":
            blocker = self._blocker(now)
            if blocker or self.prepare_call or self.stop_call or not self.stop_confirmed or not self.prepare.service_is_ready():
                self.note = blocker or "Waiting for the base or confirmed DISARM"
                return
            self.session.state = "preparing"
            self.prepare_call = self.prepare.call_async(Trigger.Request())
            self.prepare_due = now + 1.0
            self.note = "Preparing at rest"

    def _exchange(self, now, command):
        if self.peer is None:
            try:
                self.peer, _ = self.listener.accept()
                self.peer.setblocking(False)
            except BlockingIOError:
                return
            self.buffer = b""
            self.next_challenge = self.next_status = 0.0
        try:
            try:
                chunk = self.peer.recv(1024)
            except BlockingIOError:
                chunk = None
            if chunk == b"":
                self._disconnected("SSH connection closed")
                return
            if chunk:
                self.buffer += chunk
                if len(self.buffer) > 1024:
                    raise ValueError("manual input buffer exceeded")
                while b"\n" in self.buffer:
                    line, self.buffer = self.buffer.split(b"\n", 1)
                    self._handle(json.loads(line), now)
            packet = {}
            if now >= self.next_challenge:
                self.next_challenge = now + CHALLENGE_S
                packet["token"] = self.session.challenge(now)
            if now >= self.next_status:
                self.next_status = now + 0.25
                packet["status"] = {
                    "state": self.session.state, "mcu": self.mcu if now - self.mcu_received < 2 else "Unknown",
                    "command": command, "note": self.note, "collision": self.collision,
                    "odom": self.odom[2] if self.odom else None, "fault": self.fault,
                    "power": self.power.status(now), "blocker": self._blocker(now),
                }
            if packet:
                payload = (json.dumps(packet) + "\n").encode()
                if self.peer.send(payload) != len(payload):
                    raise OSError("manual telemetry backpressure")
        except (OSError, ValueError):
            self._disconnected("Manual connection failed or sent invalid data")

    def _tick(self):
        now = time.monotonic()
        if now >= self.next_route:
            self.next_route = now + 0.25
            self._refresh_route()
        if self.session.state != "disarmed":
            reason = self._blocker(now)
            if reason or now - self.last_tick >= DEADMAN_S or self.session.expired(now):
                self._halt(reason or "Manual heartbeat or publisher deadline missed")
        self.last_tick = now
        self._service_results(now)
        self._exchange(now, self.session.command(now))
        if self.session.state != "disarmed":
            # Recheck after local I/O so an overdue callback cannot restamp
            # stale intent or conceal a publication gap.
            now = time.monotonic()
            if now - self.last_tick >= DEADMAN_S or self.session.expired(now):
                self._halt("Manual heartbeat or publisher deadline missed")
            else:
                self._publish(self.session.command(now))

    def destroy_node(self):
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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
