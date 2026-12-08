import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock

import _bootstrap
from lidar_robot import protocol
from lidar_robot.config import load_config
from lidar_robot.kinematics import Twist, WheelSpeeds, twist_to_drive, twist_to_wheel_speeds
from lidar_robot.motion_session import MotionSession
from lidar_robot.wheel_feedback import WheelFeedback, limit_translation_curvature

CFG = load_config(_bootstrap.CONFIG_DIR / "robot.toml")


class WheelFeedbackTests(unittest.TestCase):
    def setUp(self):
        self.control = WheelFeedback(CFG)

    def test_feedforward_reduces_straight_duty_and_feedback_cuts_overspeed(self):
        for request, speed in ((0.05, 0.062), (-0.04, -0.047)):
            with self.subTest(request=request):
                target = Twist(request)
                initial = self.control.compute(target, WheelSpeeds(0, 0), 0)
                legacy = twist_to_drive(CFG, target)
                regulated = self.control.compute(target, WheelSpeeds(speed, speed), 100)
                self.assertLess(abs(initial.left_permille), abs(legacy.left_permille))
                self.assertLess(abs(regulated.left_permille), abs(initial.left_permille))
                self.assertLess(abs(regulated.right_permille), abs(initial.right_permille))

    def test_trim_corrects_asymmetry_only_when_both_wheels_roll(self):
        command = Twist(0.05)
        split = self.control.compute(command, WheelSpeeds(0.06, 0.03), 10)
        stalled = self.control.compute(command, WheelSpeeds(0.06, 0.0), 100)
        self.assertLess(split.left_permille, split.right_permille)
        self.assertGreater(split.right_permille, stalled.right_permille)

    def test_clockwise_assist_is_paired_and_zero_disables_it_immediately(self):
        command = Twist(0, -0.08)
        first = self.control.compute(command, WheelSpeeds(0, 0), 10)
        self.assertEqual((first.left_permille, first.right_permille), (104, -104))
        overspeed = self.control.compute(command, WheelSpeeds(0.017, 0), 100)
        self.assertLess(abs(overspeed.right_permille), 104)
        rolling = self.control.compute(command, WheelSpeeds(0.015, -0.015), 110)
        self.assertLess(abs(rolling.right_permille), 104)
        self.assertEqual(self.control.compute(Twist(), None, 111), self.control.ZERO)
        self.assertEqual(self.control.compute(command, WheelSpeeds(0, 0), 220), first)

    def test_recorded_pi_ramp_starts_one_assist_window(self):
        # Relative MCU drive-dispatch times from the 19bc02d trial.
        stopped = WheelSpeeds(0, 0)
        observed = ((0, -0.05, (27, -29)), (133, -0.08, (104, -104)),
                    (234, -0.08, (104, -104)), (366, -0.08, (44, -47)))
        for elapsed, yaw, expected in observed:
            duty = self.control.compute(Twist(0, yaw), stopped, elapsed)
            self.assertEqual((duty.left_permille, duty.right_permille), expected)
        with self.assertRaisesRegex(ValueError, "paired startup assist"):
            self.control.compute(Twist(0, -0.08), stopped, 533)

    def test_bidirectional_startup_uses_pair_once_after_a_ramp(self):
        stopped = WheelSpeeds(0, 0)
        cases = (
            (Twist(0, -0.05), Twist(0, -0.08), (104, -104)),
            (Twist(0, 0.05), Twist(0, 0.08), (-60, 60)),
        )
        for entry, target, duties in cases:
            with self.subTest(target=target):
                self.control.reset()
                self.control.compute(entry, stopped, 0)
                self.assertFalse(self.control.assist_applied)
                self._check_paired_assist(target, stopped, 133, duties)
                self._check_paired_assist(target, stopped, 265, duties)
                self.control.compute(target, stopped, 397)
                self.assertFalse(self.control.assist_applied)
                with self.assertRaisesRegex(ValueError, "did not move both wheels"):
                    self.control.compute(target, stopped, 533)

    def _check_paired_assist(self, target, speeds, elapsed, expected):
        duty = self.control.compute(target, speeds, elapsed)
        self.assertEqual((duty.left_permille, duty.right_permille), expected)
        self.assertTrue(self.control.assist_applied)

    def test_both_turns_drop_assist_at_overspeed_and_detect_later_stalls(self):
        for target, ideal in ((Twist(0, -0.08), (0.014, -0.014)),
                              (Twist(0, 0.08), (-0.014, 0.014))):
            with self.subTest(target=target):
                self.control.reset()
                self.control.compute(target, WheelSpeeds(0, 0), 0)
                self.assertTrue(self.control.assist_applied)
                too_fast = WheelSpeeds(*(speed * 2 for speed in ideal))
                duty = self.control.compute(target, too_fast, 133)
                self.assertFalse(self.control.assist_applied)
                self.assertLess(max(abs(duty.left_permille), abs(duty.right_permille)), 47)
                one_stalled = WheelSpeeds(ideal[0], 0.0)
                self.control.compute(target, one_stalled, 265)
                self.assertFalse(self.control.assist_applied)
                with self.assertRaisesRegex(ValueError, "stalled commanded wheel"):
                    self.control.compute(target, one_stalled, 783)

    def test_motion_that_is_tiny_curved_or_already_has_torque_never_gets_assist(self):
        for twist in (Twist(0.009), Twist(-0.010), Twist(0.015, 0.02),
                      Twist(0.025), Twist(-0.02), Twist(0, 0.12)):
            with self.subTest(twist=twist):
                self.control.reset()
                self.control.compute(twist, WheelSpeeds(0, 0), 0)
                self.assertFalse(self.control.assist_applied)

    def test_operating_points_suppress_slowed_translation_without_rounding(self):
        for twist in (Twist(0.05 * 0.20), Twist(0.035 * 0.20, 0.07), Twist(0.0249),
                      Twist(-0.0199), Twist(-0.025 * 0.75, -0.08)):
            with self.subTest(twist=twist):
                self.assertEqual(self.control.operating_command(twist), Twist())
                self.assertEqual(self.control.compute(twist, None, 0), self.control.ZERO)
        for twist in (Twist(0.025), Twist(-0.025 * 0.80), Twist(0, 0.08), Twist(0, -0.08)):
            with self.subTest(twist=twist):
                self.assertEqual(self.control.operating_command(twist), twist)
        for twist in (Twist(0.025), Twist(-0.025 * 0.80)):
            duty = self.control.compute(twist, WheelSpeeds(0, 0), 33)
            self.assertEqual(duty.effective, twist)
            self.assertFalse(self.control.assist_applied)

    def test_both_turns_cancel_on_final_zero_and_do_not_kick_on_a_nonzero_dip(self):
        stopped = WheelSpeeds(0, 0)
        for target in (Twist(0, -0.08), Twist(0, 0.08)):
            with self.subTest(target=target):
                self.control.reset()
                self.control.compute(target, stopped, 0)
                self.assertTrue(self.control.assist_applied)
                self.assertEqual(self.control.compute(Twist(0.003), stopped, 40), self.control.ZERO)
                self.control.compute(target, stopped, 60)
                self.assertFalse(self.control.assist_applied)
                self.assertEqual(self.control.compute(Twist(), None, 70), self.control.ZERO)
                self.control.compute(target, stopped, 160)
                self.assertTrue(self.control.assist_applied)

    def test_interrupted_ramp_and_collision_zero_cancel_assistance(self):
        stopped = WheelSpeeds(0, 0)
        ramp = Twist(0, -0.05)
        turn = Twist(0, -0.08)
        self.control.compute(ramp, stopped, 0)
        self.assertFalse(self.control.assist_applied)
        self.assertEqual(self.control.compute(Twist(), None, 50), self.control.ZERO)
        self.control.compute(ramp, stopped, 150)
        self.control.compute(turn, stopped, 250)
        self.assertTrue(self.control.assist_applied)
        self.assertEqual(self.control.compute(Twist(), None, 251), self.control.ZERO)
        self.assertFalse(self.control.assist_applied)
        self.control.compute(turn, stopped, 400)
        self.assertTrue(self.control.assist_applied)

    def test_continuous_request_cannot_retrigger_after_a_dip_or_direction_change(self):
        stopped = WheelSpeeds(0, 0)
        turn = Twist(0, -0.08)
        self.control.compute(turn, stopped, 0)
        self.assertTrue(self.control.assist_applied)
        for elapsed, interruption in ((30, Twist(0, -0.01)),
                                      (90, Twist(0, -0.05)),
                                      (150, Twist(0, 0.08))):
            self.control.compute(interruption, stopped, elapsed)
            self.assertFalse(self.control.assist_applied)
            duty = self.control.compute(turn, stopped, elapsed + 30)
            self.assertEqual((duty.left_permille, duty.right_permille), (44, -47))

    def test_overspeed_cuts_the_paired_pulse_for_remainder_of_attempt(self):
        turn = Twist(0, -0.08)
        self.control.compute(turn, WheelSpeeds(0, 0), 0)
        self.control.compute(turn, WheelSpeeds(0.016, 0), 65)
        self.assertFalse(self.control.assist_applied)
        duty = self.control.compute(turn, WheelSpeeds(0.002, 0), 130)
        self.assertEqual((duty.left_permille, duty.right_permille), (44, -47))
        with self.assertRaisesRegex(ValueError, "paired startup assist"):
            self.control.compute(turn, WheelSpeeds(0, 0), 400)

    def test_recorded_curves_are_projected_before_collision_monitor_or_stopped_at_base(self):
        recorded = ((0.035, 0.200), (0.035, 0.16377), (0.035, 0.14346), (0.03776, 0.14286))
        for linear, yaw in recorded:
            for sign in (-1, 1):
                with self.subTest(linear=linear, yaw=sign * yaw):
                    request = Twist(linear, sign * yaw)
                    self.assertEqual(self.control.operating_command(request), Twist())
                    governed = limit_translation_curvature(request, self.control.track)
                    self.assertEqual(governed.linear, request.linear)
                    self.assertGreater(governed.angular * sign, 0)
                    self.assertLess(abs(governed.angular), yaw)
                    wheels = twist_to_wheel_speeds(governed, self.control.track)
                    self.assertAlmostEqual(min(wheels.left, wheels.right), 0.020)
                    self.assertEqual(self.control.operating_command(governed), governed)

    def test_operating_points_keep_pure_axes_and_already_feasible_curves(self):
        for command in (Twist(0.025), Twist(0.05), Twist(-0.02), Twist(-0.04),
                        Twist(0, 0.08), Twist(0, -0.4), Twist(0.05, 0.10), Twist(-0.04, -0.10)):
            self.assertEqual(limit_translation_curvature(command, self.control.track), command)
            self.assertEqual(self.control.operating_command(command), command)
        for sign in (-1, 1):
            request = Twist(-0.030, sign * 0.25)
            governed = limit_translation_curvature(request, self.control.track)
            wheels = twist_to_wheel_speeds(governed, self.control.track)
            self.assertAlmostEqual(max(wheels.left, wheels.right), -0.020)
            self.assertEqual(self.control.operating_command(governed), governed)

    def test_rotation_to_curve_slowdown_and_restart_do_not_reverse_against_motion(self):
        for sign in (-1, 1):
            with self.subTest(sign=sign):
                self.control.reset()
                target = limit_translation_curvature(Twist(0.035, sign * 0.164), self.control.track)
                spin = WheelSpeeds(-sign * 0.03, sign * 0.03)
                self.control.compute(Twist(0, sign * 0.12), spin, 0)
                self.assertEqual(self.control.compute(target, spin, 100), self.control.ZERO)
                rolling = WheelSpeeds(0.03, 0.03)
                restarted = self.control.compute(target, rolling, 200)
                self.assertGreater(min(restarted.left_permille, restarted.right_permille), 0)
                # This safety-scaled twist still meets the v4 body minimum,
                # but its inside wheel is below the provisional wheel target.
                slowed = Twist(target.linear * 0.8, target.angular * 0.8)
                self.assertGreaterEqual(slowed.linear, 0.025)
                self.assertEqual(self.control.compute(slowed, rolling, 300), self.control.ZERO)
                self.assertEqual(self.control.compute(target, rolling, 400), restarted)
                self.assertFalse(self.control.assist_applied)

    def test_unverified_turn_never_applies_breakaway_assist(self):
        for yaw in (-0.08, 0.08):
            self.control.reset()
            command = self.control.compute(Twist(0, yaw), WheelSpeeds(0, 0), 0, allow_startup_assist=False)
            self.assertFalse(self.control.assist_applied)
            self.assertLess(max(abs(command.left_permille), abs(command.right_permille)), 60)

    def test_feasible_curve_still_detects_a_stalled_wheel(self):
        for yaw, speed in ((-0.164, WheelSpeeds(0.05, 0)), (0.164, WheelSpeeds(0, 0.05))):
            self.control.reset()
            target = limit_translation_curvature(Twist(0.035, yaw), self.control.track)
            self.control.compute(target, speed, 0)
            with self.assertRaisesRegex(ValueError, "stalled"):
                self.control.compute(target, speed, 650)

    def test_tiny_commands_never_get_assist_or_duty(self):
        for command in (Twist(0.003), Twist(-0.003), Twist(0, -0.02)):
            self.assertEqual(self.control.compute(command, None, 0), self.control.ZERO)

    def test_encoder_loss_and_nonfinite_values_cannot_produce_duty(self):
        for sample in (None, WheelSpeeds(float("nan"), 0.01)):
            with self.assertRaisesRegex(ValueError, "valid encoder"):
                self.control.compute(Twist(0.05), sample, 0)

    def test_reversal_waits_for_wheels_to_stop(self):
        self.control.compute(Twist(0.05), WheelSpeeds(0.04, 0.04), 0)
        self.assertEqual(self.control.compute(Twist(-0.04), WheelSpeeds(0.035, 0.029), 100),
                         self.control.ZERO)
        command = self.control.compute(Twist(-0.04), WheelSpeeds(0, 0), 200)
        self.assertLess(command.left_permille, 0)
        self.assertLess(command.right_permille, 0)

    def test_extreme_targets_obey_twist_and_configured_duty_caps(self):
        cfg = replace(CFG, limits=replace(CFG.limits, max_duty_permille=110))
        for target, capped in ((Twist(-10), Twist(-0.04)), (Twist(0, 10), Twist(0, 0.4))):
            command = WheelFeedback(cfg).compute(target, WheelSpeeds(0, 0), 0)
            self.assertEqual(command.effective, capped)
            self.assertEqual(max(abs(command.left_permille), abs(command.right_permille)), 110)
        control = WheelFeedback(cfg)
        self.assertEqual(control.compute(Twist(-10, 10), None, 0), control.ZERO)

    def test_assist_cannot_sustain_one_wheel_and_session_disarms(self):
        bridge = Mock(mcu_state=protocol.STATE_DISARMED)
        bridge.arm.side_effect = lambda: setattr(bridge, "mcu_state", protocol.STATE_ARMED)
        bridge.disarm.side_effect = lambda: setattr(bridge, "mcu_state", protocol.STATE_DISARMED) or True
        state = SimpleNamespace(now=0, speed=WheelSpeeds(0, 0))

        def drive(command):
            return self.control.compute(command, state.speed, state.now)

        session = MotionSession(bridge, drive=drive)
        self.assertTrue(session.prepare())
        command = Twist(0, -0.08)
        session.update(command)
        state.now = 200
        state.speed = WheelSpeeds(0.014, 0)
        self.assertLess(abs(session.update(command).right_permille), 104)
        state.now = 400
        with self.assertRaisesRegex(ValueError, "did not move both wheels"):
            session.update(command)
        self.assertFalse(session.active)
        self.assertEqual(bridge.mcu_state, protocol.STATE_DISARMED)
        bridge.stop.assert_called()
        self.assertIsNone(session.update(command))

    def test_stalled_straight_wheel_latches_a_failure(self):
        command = Twist(-0.04)
        self.control.compute(command, WheelSpeeds(-0.04, 0), 10)
        with self.assertRaisesRegex(ValueError, "stalled"):
            self.control.compute(command, WheelSpeeds(-0.04, 0), 660)
