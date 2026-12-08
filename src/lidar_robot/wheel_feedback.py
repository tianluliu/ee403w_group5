"""Bounded physical wheel-speed control for supervised calibration."""

import math

from .kinematics import DriveCommand, Twist, clamp_twist, twist_to_wheel_speeds


FEEDBACK_PROFILE = "wheel-feedback-v5"
MIN_FORWARD_MPS = 0.025
MIN_REVERSE_MPS = 0.020
MIN_TRANSLATING_WHEEL_MPS = 0.020


def limit_translation_curvature(twist, track):
    """Reduce yaw magnitude before Collision Monitor checks the actual shape."""
    minimum = MIN_FORWARD_MPS if twist.linear > 0 else MIN_REVERSE_MPS
    if not math.isfinite(twist.linear) or not math.isfinite(twist.angular) or abs(twist.linear) < minimum:
        return twist
    yaw_limit = (abs(twist.linear) - MIN_TRANSLATING_WHEEL_MPS) * 2 / track
    return Twist(twist.linear, math.copysign(min(abs(twist.angular), yaw_limit), twist.angular))


class WheelFeedback:
    # Effective speed per full duty, inferred from the loaded straight trials.
    FORWARD = (0.320, 0.310)
    REVERSE = (0.300, 0.300)
    MIN_TARGET = 0.004
    MOVING = 0.003
    MAX_TRIM = 18.0
    STALL_MS = 650
    ASSIST_MS = 200
    ASSIST_CHECK_MS = 400
    CW_ASSIST_DUTY = 104
    CCW_ASSIST_DUTY = 60
    ZERO = DriveCommand(0, 0, Twist())

    def __init__(self, cfg, *, speed=None):
        self.track = cfg.drivetrain.track_width_m
        self.forward = min(cfg.limits.max_linear_mps, speed.forward if speed else 0.05)
        self.reverse = min(self.forward, speed.reverse) if speed else 0.04
        self.angular = min(cfg.limits.max_angular_rps, speed.angular if speed else 0.4)
        self.duty_cap = min(cfg.limits.max_duty_permille, 500)
        self.reset()

    def reset(self):
        self._directions = (0, 0)
        self._last_motion = (None, None)
        self._assist_used = False
        self._assist_started_ms = None
        self._assist_pulsing = False
        self.assist_applied = False

    def _end_assist(self):
        self._assist_started_ms = None
        self._assist_pulsing = False

    def operating_command(self, twist):
        # Stop the complete request if the downstream safety chain has
        # reduced translation below the supported operating points.
        if 0 < twist.linear < MIN_FORWARD_MPS or -MIN_REVERSE_MPS < twist.linear < 0:
            return Twist()
        if twist.linear and abs(twist.linear) - abs(twist.angular) * self.track / 2 < MIN_TRANSLATING_WHEEL_MPS - 1e-9:
            return Twist()
        return twist

    def _startup_duty(self, twist, directions, feedforward):
        if twist.linear != 0.0 or not 0.075 <= abs(twist.angular) <= 0.18:
            return 0
        if directions == (1, -1):
            return min(self.duty_cap, self.CW_ASSIST_DUTY)
        duty = min(self.duty_cap, self.CCW_ASSIST_DUTY)
        return duty if directions == (-1, 1) and max(feedforward) < duty else 0

    def compute(self, twist, measured, now_ms, *, allow_startup_assist=True):
        self.assist_applied = False
        if twist == Twist():
            self.reset()
            return self.ZERO
        target_twist = clamp_twist(twist, self.forward, self.angular)
        target_twist = self.operating_command(Twist(max(-self.reverse, target_twist.linear), target_twist.angular))
        target = twist_to_wheel_speeds(target_twist, self.track)
        requested = (target.left, target.right)
        directions = tuple(0 if abs(v) < self.MIN_TARGET else int(math.copysign(1, v))
                           for v in requested)
        if directions == (0, 0):
            self._end_assist()
            self._directions = directions
            return self.ZERO
        if measured is None or not all(math.isfinite(v) for v in (measured.left, measured.right)):
            self.reset()
            raise ValueError("wheel feedback requires a valid encoder sample")

        speeds = (measured.left, measured.right)
        if any(sign * speed < -self.MOVING for sign, speed in zip(directions, speeds)):
            self._end_assist()
            self._directions = (0, 0)
            return self.ZERO

        if directions != self._directions:
            self._directions = directions
            self._last_motion = (now_ms, now_ms)
            self._end_assist()

        moving = tuple(sign * speed >= self.MOVING for sign, speed in zip(directions, speeds))
        self._last_motion = tuple(now_ms if is_moving else previous
                                  for is_moving, previous in zip(moving, self._last_motion))
        for sign, last_motion in zip(directions, self._last_motion):
            if sign and now_ms - last_motion >= self.STALL_MS:
                self.reset()
                raise ValueError("wheel feedback detected a stalled commanded wheel")

        # The smoother can establish both wheel signs before the angular
        # request reaches the assist band. Keep one attempt per nonzero
        # request, including through dips below the band or changes of sign.
        feedforward = tuple(abs(v) * 1000 / (self.FORWARD if sign > 0 else self.REVERSE)[i]
                            for i, (v, sign) in enumerate(zip(requested, directions)))
        assist_duty = self._startup_duty(target_twist, directions, feedforward) if allow_startup_assist else 0
        if not assist_duty or all(moving):
            self._end_assist()
        if all(moving):
            self._assist_used = True
        if (assist_duty and not self._assist_used
                and all(abs(speed) < self.MOVING for speed in speeds)):
            self._assist_used = True
            self._assist_started_ms = now_ms
            self._assist_pulsing = True

        if self._assist_started_ms is not None:
            assist_age = now_ms - self._assist_started_ms
            if assist_age >= self.ASSIST_CHECK_MS:
                self.reset()
                raise ValueError("paired startup assist did not move both wheels")
            # Once either wheel reaches its target, ordinary control resumes
            # for both. Keep checking for paired motion until the deadline.
            if assist_age >= self.ASSIST_MS or any(
                sign * speed >= abs(v) for v, speed, sign in zip(requested, speeds, directions)
            ):
                self._assist_pulsing = False
            if self._assist_pulsing:
                self.assist_applied = True
                left, right = directions
                return DriveCommand(left * assist_duty, right * assist_duty, target_twist)

        can_trim_up = all(active == 0 or rolling for active, rolling in zip(directions, moving))
        duties = []
        for i, (v, speed, sign) in enumerate(zip(requested, speeds, directions)):
            if not sign:
                duties.append(0.0)
                continue
            trim = 2200 * (abs(v) - sign * speed)
            # A lagging wheel cannot get extra duty until the demanded wheels
            # are moving. Overspeed can always reduce duty.
            trim = max(-self.MAX_TRIM, min(self.MAX_TRIM if can_trim_up else 0.0, trim))
            duties.append(sign * max(0.0, feedforward[i] + trim))

        peak = max(map(abs, duties))
        scale = min(1.0, self.duty_cap / peak) if peak else 1.0
        left, right = (round(duty * scale) for duty in duties)
        return DriveCommand(left, right, target_twist)
