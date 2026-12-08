"""Exercise the real local command timer and authenticated relay boundary without motors."""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

from lidar_robot.manual_link import ManualLink

try:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry
    from nav2_msgs.msg import CollisionMonitorState
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from robot_base_bridge.manual_receiver import ManualReceiver
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


class FakePower:
    value = "OK"

    def __init__(self):
        from threading import Event
        self.done = Event()

    def status(self, _now):
        return self.value


@unittest.skipUnless(HAVE_ROS, "Requires ROS 2 Jazzy and the base bridge overlay")
class ManualReceiverTests(unittest.TestCase):
    def test_steady_publication_and_fail_closed_session_over_socket(self):
        self.exercise_manual_connection(supervised=False)

    def test_supervised_advisory_keeps_operator_command_and_fault_stops(self):
        self.exercise_manual_connection(supervised=True)

    def exercise_manual_connection(self, *, supervised):
        rclpy.init(domain_id=229 if not supervised else 230)
        directory = tempfile.TemporaryDirectory()
        power = FakePower()
        path = Path(directory.name) / ".ee403w-manual" / "control.sock"
        receiver = ManualReceiver(socket_path=path, power=power, parameter_overrides=[
            Parameter("supervised", value=supervised),
        ])
        executor = SingleThreadedExecutor()
        executor.add_node(receiver)
        nodes = [Node(name) for name in ("fake_base", "velocity_smoother",
                                        "physical_twist_governor", "collision_monitor")]
        simulator, smoother, governor, monitor = nodes
        for node in nodes:
            executor.add_node(node)
        events, commands = [], []

        def service(name, response):
            events.append(name)
            response.success = True
            response.message = f"{name} acknowledged"
            return response

        def active(_, response):
            response.current_state.id = State.PRIMARY_STATE_ACTIVE
            return response

        simulator.create_service(Trigger, "/physical_base/prepare_motion", lambda _, r: service("prepare", r))
        simulator.create_service(Trigger, "/physical_base/stop", lambda _, r: service("stop", r))
        simulator.create_subscription(TwistStamped, "/cmd_vel_nav", lambda m: commands.append(
            (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, m.twist.linear.x, m.twist.angular.z)), 10)
        smoother.create_publisher(TwistStamped, "/cmd_vel_smoothed_raw", 1)
        governor.create_publisher(TwistStamped, "/cmd_vel_smoothed", 1)
        monitor.create_publisher(TwistStamped, "/cmd_vel", 1)
        collision = monitor.create_publisher(CollisionMonitorState, "/collision_monitor_state", 1)
        smoother.create_service(GetState, "~/get_state", active)
        monitor.create_service(GetState, "~/get_state", active)
        scan = simulator.create_publisher(LaserScan, "/scan", 1)
        odom = simulator.create_publisher(Odometry, "/odom", 1)
        encoders = simulator.create_publisher(String, "/physical/encoders", 1)
        fault = simulator.create_publisher(String, "/physical/base_fault", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        peer = None
        relay = None
        incoming = b""
        token = None
        last_scan = 0.0
        last_reply = 0

        def pump(seconds, *, key="", heartbeat=True, arm=False, jitter=False, ui=None):
            nonlocal incoming, token, last_scan, last_reply
            deadline = time.monotonic() + seconds
            send_after = 0.0
            while time.monotonic() < deadline:
                if ui is not None:
                    ui.update(time.monotonic(), key)
                if time.monotonic() - last_scan > 0.035:
                    last_scan = time.monotonic()
                    stamp = simulator.get_clock().now().to_msg()
                    laser = LaserScan(range_min=0.05, range_max=12.0,
                                      ranges=[0.4 if supervised else 2.0])
                    laser.header.frame_id = "laser"
                    laser.header.stamp = stamp
                    scan.publish(laser)
                    measurement = Odometry(child_frame_id="base_link")
                    measurement.header.frame_id = "odom"
                    measurement.header.stamp = stamp
                    measurement.pose.pose.orientation.w = 1.0
                    odom.publish(measurement)
                executor.spin_once(timeout_sec=0.004)
                fd = relay.stdout.fileno() if relay else (peer.fileno() if peer else None)
                if fd is not None:
                    try:
                        incoming += os.read(fd, 4096)
                    except BlockingIOError:
                        pass
                while b"\n" in incoming:
                    line, incoming = incoming.split(b"\n", 1)
                    packet = json.loads(line)
                    if "token" in packet:
                        token = packet["token"]
                if token is not None and heartbeat and time.monotonic() >= send_after:
                    frame = (json.dumps({"token": token, "key": key, "arm": arm, "gui_age_ms": 0}) + "\n").encode()
                    if relay:
                        relay.stdin.write(frame)
                        relay.stdin.flush()
                    else:
                        peer.sendall(frame)
                        if jitter and token % 5 == 0:
                            peer.sendall(frame)
                    last_reply = token
                    if jitter:
                        send_after = time.monotonic() + (0.055 if token % 3 else 0.013)
                    token = None
                    arm = False

        def connect():
            nonlocal peer
            peer = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            peer.connect(str(path))
            peer.setblocking(False)

        try:
            connect()
            pump(0.7)
            pump(0.2, key="w")
            self.assertFalse(commands)
            pump(0.25, arm=True)
            self.assertEqual(receiver.session.state, "enabled")
            original_refresh = receiver._refresh_route

            def slow_graph_query():
                time.sleep(0.18)
                original_refresh()

            with patch.object(receiver, "_refresh_route", side_effect=slow_graph_query):
                pump(float(os.environ.get("EE403W_MANUAL_STREAM_TEST_S", "3")), key="w", jitter=True)
            status = receiver._status(time.monotonic())
            self.assertEqual(status["manual_mode"], "supervised" if supervised else "protected")
            self.assertEqual(status["command"], (0.05, 0.0))
            if supervised:
                self.assertIn("0.40 m", status["advisory"])
            else:
                self.assertEqual(status["advisory"], "")
            samples = [stamp for stamp, linear, _ in commands if linear == 0.05]
            self.assertGreaterEqual(len(samples), 100)
            # ROS publishes between SSH heartbeats and retains the 150 ms deadline.
            self.assertLess(max(b - a for a, b in zip(samples, samples[1:])), 150_000_000)
            peer.sendall((json.dumps({"event": "idle", "token": last_reply}) + "\n").encode())
            stops_before = events.count("stop")
            pump(0.25)
            self.assertEqual(commands[-1][1:], (0.0, 0.0))
            self.assertEqual(receiver.session.state, "enabled")
            self.assertEqual(events.count("stop"), stops_before)
            pump(0.2, key="s")
            self.assertEqual(commands[-1][1:], (-0.04, 0.0))
            # Reproduce the field trace: a gap longer than the movement
            # budget, on a connection that is still delivering challenges.
            pump(0.04, heartbeat=False)
            delayed = receiver.session.sequence
            pump(0.18, heartbeat=False)
            peer.sendall((json.dumps({
                "token": delayed, "key": "s", "arm": False, "gui_age_ms": 0,
            }) + "\n").encode())
            pump(0.06, heartbeat=False)
            self.assertEqual(receiver.session.used, delayed)
            self.assertGreaterEqual(receiver.session.challenge_age_ms, 150.0)
            self.assertEqual(commands[-1][1:], (0.0, 0.0))
            self.assertEqual(receiver.session.state, "enabled")
            self.assertEqual(events.count("stop"), stops_before)
            pump(0.20, key="s")
            self.assertEqual(commands[-1][1:], (-0.04, 0.0))
            self.assertEqual(events.count("stop"), stops_before)

            # Repeat release and neutral heartbeats without an arm gesture.
            for _ in range(3):
                peer.sendall((json.dumps({"event": "idle", "token": last_reply}) + "\n").encode())
                pump(0.55, jitter=True)
                self.assertEqual(receiver.session.state, "enabled")
                self.assertEqual(commands[-1][1:], (0.0, 0.0))
                pump(0.18, key="w", jitter=True)
                self.assertEqual(commands[-1][1:], (0.05, 0.0))

            pump(0.45, heartbeat=False)
            self.assertEqual(events[-1], "stop")
            self.assertEqual(receiver.session.state, "disarmed")
            count = len(events)
            pump(0.18, key="w")
            self.assertEqual(len(events), count)
            pump(0.25, arm=True)
            peer.sendall(b'{"event":"stop"}\n')
            pump(0.1)
            self.assertEqual(receiver.session.state, "disarmed")
            self.assertTrue(receiver.stop_confirmed)
            encoders.publish(String(data=json.dumps({
                "diagnostic_stamp_ns": receiver.disarm_ack_ns - 1,
                "encoder_snapshot": {"state": "ARMED"},
            })))
            pump(0.10)
            self.assertEqual(receiver._status(time.monotonic())["mcu"], "DISARMED")
            stops_before = events.count("stop")
            peer.sendall(b'{"event":"ssh_deadline"}\n{"event":"stop"}\n')
            pump(0.1)
            self.assertEqual(events.count("stop"), stops_before)
            pump(0.25, arm=True)
            self.assertEqual(receiver.session.state, "enabled")
            receiver.last_tick -= 0.16
            pump(0.10)
            self.assertIn("Pi velocity publisher gap", receiver.note)
            self.assertEqual(receiver.session.state, "disarmed")
            pump(0.25, arm=True)
            peer.sendall(b'{"event":"focus_loss"}\n')
            pump(0.1)
            self.assertIn("GUI focus lost", receiver.note)
            power.value = "Undervoltage detected"
            pump(0.25, arm=True)
            self.assertEqual(events[-1], "stop")
            power.value = "OK"
            pump(0.25, arm=True)
            peer.sendall(b'{"malformed":true}\n')
            pump(0.12, heartbeat=False)
            self.assertEqual(receiver.session.state, "disarmed")
            self.assertEqual(events[-1], "stop")
            peer.close()
            peer = None
            token = None

            # A disappearing SSH relay is an actual socket EOF, with no
            # final command from the departed client.
            script = Path(__file__).resolve().parents[2] / "scripts/manual_rover.py"
            relay = subprocess.Popen([sys.executable, str(script), "--relay"],
                                     env={**os.environ, "HOME": directory.name},
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            os.set_blocking(relay.stdout.fileno(), False)
            pump(0.18)
            pump(0.25, arm=True)
            pump(0.15, key="w")
            self.assertEqual(receiver.session.state, "enabled")
            relay.kill()
            relay.communicate(timeout=1)
            relay = None
            pump(0.30, heartbeat=False)
            self.assertEqual(receiver.session.state, "disarmed")
            self.assertEqual(events[-1], "stop")
            self.assertTrue(receiver.stop_confirmed)

            # The real Mac transport worker runs independently from Tk.
            # Keep the ROS sensors moving while withholding the GUI proof.
            start = subprocess.Popen
            with patch("lidar_robot.manual_link.subprocess.Popen", side_effect=lambda _, **options: start(
                [sys.executable, str(script), "--relay"], env={**os.environ, "HOME": directory.name}, **options,
            )):
                ui = ManualLink("fixture")
                pump(0.5, ui=ui)
                self.assertTrue(ui.connected, ui.reason)
                ui.request("arm")
                pump(0.35, ui=ui)
                self.assertEqual(receiver.session.state, "enabled")
                pump(float(os.environ.get("EE403W_MANUAL_IDLE_TEST_S", "1.5")), ui=ui)
                self.assertEqual(receiver.session.state, "enabled")
                self.assertEqual(commands[-1][1:], (0.0, 0.0))
                pump(0.30, key="w", ui=ui)
                self.assertEqual(commands[-1][1:], (0.05, 0.0))
                pump(0.25)
                self.assertIn("Mac GUI event-loop", ui.notice)
                self.assertTrue(receiver.note.startswith(("Mac GUI event-loop", "Manual link deadline"))
                                or "Mac GUI event-loop" in receiver.note, receiver.note)
                self.assertEqual(receiver.session.state, "disarmed")
                self.assertTrue(ui.connected)
                pump(0.25, key="w", ui=ui)
                self.assertEqual(receiver.session.state, "disarmed")
                ui.request("operator_disconnect")
                pump(0.20)
                self.assertTrue(ui.closed)
                self.assertIn("disconnected", ui.reason)
                self.assertTrue(receiver.stop_confirmed)

            connect()
            pump(0.25)
            pump(0.25, arm=True)
            def report_base(**fields):
                encoders.publish(String(data=json.dumps({
                    "encoder_snapshot": {"state": "DISARMED"}, **fields,
                })))

            report_base(diagnostic_stamp_ns=receiver.prepared_after_ns - 1,
                        session_revoke_reason="stale_cmd_without_lease")
            pump(0.10)
            self.assertEqual(receiver.session.state, "enabled")
            report_base(diagnostic_stamp_ns=receiver.prepared_after_ns, encoder_hold=True)
            pump(0.10)
            self.assertIn("Base encoder reply hold", receiver.note)
            self.assertEqual(receiver.session.state, "disarmed")
            pump(0.25, arm=True)
            report_base(diagnostic_stamp_ns=receiver.prepared_after_ns,
                        session_revoke_reason="stale_cmd_without_lease")
            pump(0.10)
            self.assertIn("Base final velocity became stale", receiver.note)
            self.assertEqual(receiver.session.state, "disarmed")
            pump(0.25, arm=True)
            pump(0.18, key="w")
            collision.publish(CollisionMonitorState(polygon_name="invalid source"))
            pump(0.12, key="w")
            self.assertIn("Collision Monitor scan or TF unavailable", receiver.note)
            self.assertEqual(receiver.session.state, "disarmed")
            collision.publish(CollisionMonitorState())
            pump(0.1)
            pump(0.25, arm=True)
            fault.publish(String(data="wheel stall"))
            pump(0.15, key="w")
            self.assertEqual(receiver.session.state, "disarmed")
            self.assertEqual(events[-1], "stop")
            pump(0.25, arm=True)
            self.assertEqual(receiver.session.state, "disarmed")
        finally:
            if relay:
                relay.kill()
                relay.communicate(timeout=1)
            if peer:
                peer.close()
            executor.shutdown()
            receiver.destroy_node()
            for node in nodes:
                node.destroy_node()
            rclpy.try_shutdown()
            directory.cleanup()
