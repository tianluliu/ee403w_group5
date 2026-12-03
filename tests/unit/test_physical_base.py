import dataclasses
import math
import unittest
from unittest.mock import Mock, patch

import _bootstrap
from lidar_robot import protocol
from lidar_robot.bridge import EncoderSnapshot, LinkError, MotorBridge, ProtocolMismatch, TransportDown
from lidar_robot.clock import FakeClock
from lidar_robot.config import ConfigError, IncompleteHardwareConfig, load_config, parse_config
from lidar_robot.kinematics import Twist
from lidar_robot.mock_mcu import MockMotorController
from lidar_robot.motion_session import MotionSession
from lidar_robot.odometry import EncoderOdometry, signed_delta
from lidar_robot.transport import LoopbackTransport, SerialTransport, TransportError


REAL = load_config(_bootstrap.CONFIG_DIR / "robot.toml")
MOCK = load_config(_bootstrap.CONFIG_DIR / "robot.mock.toml")


def calibrated_config():
    return dataclasses.replace(
        REAL,
        drivetrain=dataclasses.replace(REAL.drivetrain, wheel_radius_m=0.05, track_width_m=0.25,
                                      output_free_speed_rpm=70, left_motor_sign=1, right_motor_sign=-1),
        encoders=dataclasses.replace(REAL.encoders, left_sign=-1, right_sign=1),
    )


class SerialTransportTests(unittest.TestCase):
    def setUp(self):
        self.port = Mock()
        self.clock = FakeClock()
        self.factory = Mock(return_value=self.port)
        self.transport = SerialTransport("/dev/serial/by-id/test", clock=self.clock,
                                         serial_factory=self.factory)
        self.addCleanup(self.transport.close)

    def test_port_settings_open_reset_quiet_period_and_bounded_read(self):
        self.factory.assert_called_once_with(
            port="/dev/serial/by-id/test", baudrate=115200, bytesize=8, parity="N",
            stopbits=1, timeout=0, write_timeout=0.15, exclusive=True,
        )
        self.assertEqual(self.clock.now_ms(), 2000)
        self.port.reset_input_buffer.assert_called_once_with()
        self.port.in_waiting = 500
        self.port.read.return_value = b"$PART"
        self.assertEqual(self.transport.read(), b"$PART")
        self.port.read.assert_called_once_with(256)

    def test_short_write_and_usb_failure_surface(self):
        self.port.write.return_value = 1
        with self.assertRaisesRegex(TransportError, "incomplete"):
            self.transport.write(b"abc")
        self.port.in_waiting = 2
        self.port.read.side_effect = OSError("unplugged")
        with self.assertRaisesRegex(TransportDown, "unplugged"):
            MotorBridge(self.transport, REAL, self.clock).connect()
        self.transport.close()
        self.transport.close()
        self.port.close.assert_called_once()
        with self.assertRaisesRegex(TransportError, "closed"):
            self.transport.read()

    def test_write_timeout_is_fatal_and_timed(self):
        def timeout(_packet):
            self.clock.advance(150)
            raise TimeoutError("Write timeout")

        self.port.in_waiting = 0
        self.port.read.return_value = b""
        self.port.write.side_effect = timeout
        bridge = MotorBridge(self.transport, REAL, self.clock)
        with self.assertRaisesRegex(TransportDown, "serial write: Write timeout"):
            bridge.connect()
        self.port.write.assert_called_once()
        self.assertEqual(bridge.stats.last_write_ms, 150)
        self.assertEqual(bridge.stats.max_write_ms, 150)
        self.assertEqual(bridge.stats.last_request_ms, 150)
        self.assertEqual(bridge.stats.max_request_ms, 150)
        self.assertIn("Write timeout", bridge.last_error)

    def test_open_reset_flush_failure_releases_port(self):
        self.port.reset_input_buffer.side_effect = OSError("unplugged")
        with self.assertRaisesRegex(TransportError, "unplugged"):
            SerialTransport("/dev/ttyACM0", clock=self.clock, serial_factory=self.factory)
        self.port.close.assert_called_once()


class EncoderProtocolTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.mcu = MockMotorController(self.clock, caps=3)
        self.transport = LoopbackTransport(self.mcu, read_chunk=1)
        self.bridge = MotorBridge(self.transport, REAL, self.clock)

    def test_signed_boundaries_and_non_destructive_reads(self):
        self.bridge.connect()
        self.mcu.encoder_counts = (-(1 << 31), (1 << 31) - 1)
        self.clock.advance((1 << 32) - 1)
        expected = EncoderSnapshot(*self.mcu.encoder_counts, (1 << 32) - 1, protocol.STATE_DISARMED)
        self.assertEqual(self.bridge.read_encoders(), expected)
        self.assertEqual(self.bridge.read_encoders(), expected)
        self.assertEqual([protocol.decode(frame).fields[0] for frame in self.transport.write_log],
                         ["1", "2", "3"])

    def test_old_firmware_handshakes_and_refuses_enc_query(self):
        old_mcu = MockMotorController(self.clock, caps=1)
        transport = LoopbackTransport(old_mcu)
        bridge = MotorBridge(transport, REAL, self.clock)
        self.assertTrue(bridge.connect().has_encoders)
        with self.assertRaisesRegex(ProtocolMismatch, "flash"):
            bridge.read_encoders()
        self.assertEqual([protocol.decode(frame).cmd for frame in transport.write_log], ["HELLO"])
        self.assertEqual(protocol.decode(old_mcu.feed(protocol.encode("ENC", 2))).fields,
                         ("2", "UNKNOWN_CMD"))

    def test_invalid_snapshot_fields_are_rejected(self):
        self.bridge.connect()
        for fields in [
            ("2147483648", "0", "0", "DISARMED"),
            ("-2147483649", "0", "0", "DISARMED"),
            ("+1", "0", "0", "DISARMED"),
            ("0", "0", "4294967296", "DISARMED"),
            ("0", "0", "-1", "DISARMED"),
            ("0", "0", "1", "UNKNOWN"),
            ("0", "0", "0"),
        ]:
            with self.subTest(fields=fields), self.assertRaises(ProtocolMismatch):
                with patch.object(self.bridge, "_request",
                                                return_value=protocol.Frame("ENC", ("2", *fields))):
                    self.bridge.read_encoders()


class OdometryTests(unittest.TestCase):
    def setUp(self):
        self.odom = EncoderOdometry(calibrated_config())

    def update(self, left, right, uptime, host):
        return self.odom.update(EncoderSnapshot(left, right, uptime, protocol.STATE_DISARMED), host)

    def test_straight_travel_and_configurable_forward_sign(self):
        self.update(0, 0, 10, 100)
        p = self.update(-8400, 8400, 1010, 1100)
        self.assertEqual((p.left_delta, p.right_delta), (8400, 8400))
        self.assertAlmostEqual(p.x, math.pi * 0.1)
        self.assertAlmostEqual(p.linear_mps, math.pi * 0.1)
        self.assertEqual((p.y, p.yaw, p.angular_rps), (0, 0, 0))

    def test_positive_turn_and_exact_arc(self):
        self.update(0, 0, 0, 0)
        p = self.update(0, 8400, 1000, 1000)
        turn = math.pi * 0.1 / 0.25
        self.assertAlmostEqual(p.yaw, turn)
        self.assertAlmostEqual(p.angular_rps, turn)
        self.assertAlmostEqual(p.x, 0.125 * math.sin(turn))
        self.assertAlmostEqual(p.y, 0.125 * (1 - math.cos(turn)))

    def test_signed_and_uptime_rollover_with_duplicate_time(self):
        self.assertEqual(signed_delta(-(1 << 31), (1 << 31) - 1), 1)
        self.assertEqual(signed_delta((1 << 31) - 1, -(1 << 31)), -1)
        self.update(-(1 << 31), (1 << 31) - 1, (1 << 32) - 10, 100)
        self.assertIsNone(self.update(0, 0, (1 << 32) - 10, 101))
        p = self.update((1 << 31) - 1, -(1 << 31), 10, 120)
        self.assertEqual((p.left_delta, p.right_delta), (1, 1))

    def test_stationary_samples_keep_producing_origin_and_zero_velocity(self):
        for stamp in (100, 133, 166, 199, 232):
            with self.subTest(stamp=stamp):
                pose = self.update(1234, -4321, stamp, stamp)
                self.assertIsNotNone(pose)
                self.assertEqual((pose.x, pose.y, pose.yaw), (0, 0, 0))
                self.assertEqual((pose.left_delta, pose.right_delta), (0, 0))
                self.assertEqual((pose.linear_mps, pose.angular_rps), (0, 0))

    def test_reset_and_excessive_gap_do_not_create_pose_jump(self):
        self.update(500, 500, 22200, 200)
        with self.assertRaisesRegex(ValueError, "discontinuity"):
            self.update(0, 0, 10, 220)
        with self.assertRaisesRegex(ValueError, "sample gap"):
            self.update(600, 600, 23800, 1800)
        self.assertEqual(self.odom.pose.x, 0)


class SessionTests(unittest.TestCase):
    def setUp(self):
        class PhysicalLoopback(LoopbackTransport):
            @property
            def is_simulated(self):
                return False

        self.clock = FakeClock()
        cfg = dataclasses.replace(calibrated_config(), safety=dataclasses.replace(REAL.safety, motors_enabled=True))
        self.mcu = MockMotorController(self.clock, caps=3)
        self.link = PhysicalLoopback(self.mcu)
        self.bridge = MotorBridge(self.link, cfg, self.clock)
        self.bridge.connect()
        self.session = MotionSession(self.bridge)
        self.move = Twist(0.08, 0)

    def commands(self):
        return [protocol.decode(frame).cmd for frame in self.link.write_log]

    def test_watchdog_disarm_requires_explicit_preparation(self):
        self.session.update(self.move)
        self.session.update(Twist())
        self.session.update(self.move)
        self.assertNotIn("ARM", self.commands())
        self.assertTrue(self.session.prepare())
        self.session.update(Twist())  # idle zeros must not consume explicit preparation
        self.session.update(self.move)
        left, right = self.mcu.outputs
        self.assertGreater(left, 0)
        self.assertLess(right, 0)
        self.clock.advance(500)
        self.assertEqual(self.bridge.read_encoders().state, protocol.STATE_DISARMED)
        self.session.update(self.move)
        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 1)
        self.session.update(Twist())
        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 1)
        self.assertTrue(self.session.prepare())
        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 2)

    def test_fresh_zeros_hold_active_session_and_nonzero_resumes(self):
        self.assertTrue(self.session.prepare())
        self.session.update(Twist())
        self.assertTrue(self.session.ready)
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)

        self.session.update(self.move)
        self.assertTrue(self.session.active)
        self.assertEqual(self.mcu.state, protocol.STATE_ARMED)
        before = len(self.link.write_log)
        for _ in range(8):
            self.clock.advance(100)
            self.session.update(Twist())
            self.assertEqual(self.mcu.outputs, (0, 0))
            self.assertEqual(self.mcu.state, protocol.STATE_ARMED)
            self.assertTrue(self.session.active)
        for request in self.link.write_log[before:]:
            frame = protocol.decode(request)
            self.assertEqual((frame.cmd, frame.fields[1:]), ("DRV", ("0", "0", "250")))

        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 1)
        self.assertGreater(self.mcu.outputs[0], 0)

    def test_only_acknowledged_drive_returns_duty_for_trace(self):
        self.assertIsNone(self.session.update(self.move))
        self.assertTrue(self.session.prepare())
        self.assertIsNone(self.session.update(Twist()))
        drive = self.session.update(self.move)
        self.assertEqual(self.bridge.last_acknowledged_drive,
                         (drive.left_permille, -drive.right_permille))
        self.assertEqual(self.bridge.last_acknowledged_drive, self.mcu.outputs)
        stopped = self.session.update(self.move, still_fresh=lambda: False,
                                      allow_stale_zero=lambda: True)
        self.assertEqual((stopped.left_permille, stopped.right_permille), (0, 0))
        self.assertEqual(self.bridge.last_acknowledged_drive, (0, 0))

    def test_operator_inhibit_stops_and_revokes_session(self):
        self.assertTrue(self.session.prepare())
        self.session.update(self.move)
        self.assertTrue(self.session.inhibit())
        self.assertEqual(self.commands()[-2:], ["STOP", "DISARM"])
        self.assertEqual(self.mcu.outputs, (0, 0))
        before = list(self.commands())
        self.session.update(Twist())
        self.session.update(self.move)
        self.assertEqual(self.commands(), before)
        self.assertTrue(self.session.prepare())
        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 2)

    def test_invalid_twist_stops_and_revokes_session(self):
        self.assertTrue(self.session.prepare())
        self.session.update(self.move)
        with self.assertRaises(ValueError):
            self.session.update(Twist(float("nan"), 0))
        self.assertEqual(self.commands()[-2:], ["STOP", "DISARM"])
        self.assertEqual(self.mcu.outputs, (0, 0))
        self.assertFalse(self.session.active)
        self.assertFalse(self.session.ready)
        self.session.update(self.move)
        self.assertEqual(self.commands().count("ARM"), 1)

    def test_stale_while_arming_and_stale_active_stream(self):
        self.session.prepare()
        self.session.update(self.move, still_fresh=lambda: False)
        self.assertEqual(self.commands()[-3:], ["ARM", "STOP", "DISARM"])
        self.session.update(self.move)
        self.assertNotIn("DRV", self.commands())
        self.session.prepare()
        self.session.update(self.move)
        self.session.update(None)
        self.assertEqual(self.commands()[-2:], ["STOP", "DISARM"])
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertFalse(self.session.active)
        self.assertFalse(self.session.ready)
        self.session.update(self.move)
        self.assertEqual(self.commands().count("DRV"), 1)
        self.assertEqual(self.mcu.outputs, (0, 0))

    def test_dropped_drive_not_replayed_and_close_stops_then_disarms(self):
        self.session.prepare()
        self.session.update(self.move)
        self.link.drop_replies = 1
        with self.assertRaises(LinkError):
            self.session.update(self.move)
        self.session.update(self.move)
        self.assertEqual(self.commands().count("DRV"), 2)
        self.bridge.close()
        self.assertEqual(self.commands()[-2:], ["STOP", "DISARM"])
        self.assertFalse(self.link.is_open)


    def test_unplug_and_new_transport_require_a_new_stationary_boundary(self):
        self.session.prepare()
        self.session.update(self.move)
        self.link.connected = False
        with self.assertRaises(TransportDown):
            self.session.update(self.move)
        self.clock.advance(500)
        self.mcu.tick()
        self.assertEqual(self.mcu.state, protocol.STATE_DISARMED)
        self.assertEqual(self.mcu.outputs, (0, 0))

        reset_mcu = MockMotorController(self.clock, caps=3)
        replacement = type(self.link)(reset_mcu)
        cfg = dataclasses.replace(calibrated_config(), safety=dataclasses.replace(REAL.safety, motors_enabled=True))
        bridge = MotorBridge(replacement, cfg, self.clock)
        bridge.connect()
        fresh_session = MotionSession(bridge)
        fresh_session.update(self.move)
        self.assertEqual([protocol.decode(frame).cmd for frame in replacement.write_log], ["HELLO"])


class PhysicalConfigTests(unittest.TestCase):
    def test_measured_encoder_signs_give_forward_odometry(self):
        odom = EncoderOdometry(REAL)
        odom.update(EncoderSnapshot(415, -6551, 100, protocol.STATE_DISARMED), 100)
        pose = odom.update(EncoderSnapshot(8815, -14951, 1100, protocol.STATE_DISARMED), 1100)
        self.assertEqual((pose.left_delta, pose.right_delta), (8400, 8400))
        self.assertAlmostEqual(pose.left_mps, math.tau * 0.045)
        self.assertAlmostEqual(pose.right_mps, pose.left_mps)
        self.assertAlmostEqual(pose.x, pose.left_mps)
        self.assertEqual((pose.y, pose.yaw), (0, 0))

    def test_real_config_allows_calibrated_sensors_and_refuses_mock(self):
        for scope in ("physical_odometry", "physical_lidar", "physical_navigation", "physical_drive"):
            with self.subTest(scope=scope):
                REAL.require_complete(scope)
                with self.assertRaisesRegex(IncompleteHardwareConfig, "mock configuration"):
                    MOCK.require_complete(scope)
        self.assertFalse(REAL.safety.motors_enabled)

    def test_footprint_has_order_origin_and_positive_padding(self):
        polygon = [[-0.2, -0.17], [0.18, -0.17], [0.18, 0.17], [-0.2, 0.17]]
        cfg = parse_config({"body": {"footprint": polygon, "footprint_padding_m": 0.02}})
        cfg.require_complete("physical_navigation")
        self.assertEqual(cfg.body.footprint[0], (-0.2, -0.17))
        for vertices in (polygon[:2], polygon[::2] + polygon[1::2],
                         [[x + 2, y] for x, y in polygon]):
            with self.subTest(vertices=vertices), self.assertRaises(ConfigError):
                parse_config({"body": {"footprint": vertices}})

    def test_encoder_and_motor_signs_require_explicit_unit_polarity(self):
        for section, name in (("encoders", "left_sign"), ("drivetrain", "right_motor_sign")):
            with self.subTest(name=name), self.assertRaises(ConfigError):
                parse_config({section: {name: 0}})
