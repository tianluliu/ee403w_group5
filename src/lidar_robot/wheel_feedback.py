"""Bounded physical wheel-speed control for supervised calibration."""

import math

from .kinematics import DriveCommand, Twist, clamp_twist, twist_to_wheel_speeds


FEEDBACK_PROFILE = "wheel-feedback-v1"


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
    ASSIST_DUTY = 104
    ZERO = DriveCommand(0, 0, Twist())

    def __init__(self, cfg):
        self.track = cfg.drivetrain.track_width_m
        self.forward = min(cfg.limits.max_linear_mps, 0.05)
        self.angular = min(cfg.limits.max_angular_rps, 0.4)
        self.duty_cap = min(cfg.limits.max_duty_permille, 500)
        self.reset()

    def reset(self):
        self._directions = (0, 0)
        self._last_motion = (None, None)
        self._started = None
        self._assist = False

    def compute(self, twist, measured, now_ms):
        target_twist = clamp_twist(twist, self.forward, self.angular)
        target_twist = Twist(max(-0.04, target_twist.linear), target_twist.angular)
        target = twist_to_wheel_speeds(target_twist, self.track)
        requested = (target.left, target.right)
        directions = tuple(0 if abs(v) < self.MIN_TARGET else int(math.copysign(1, v))
                           for v in requested)
        if directions == (0, 0):
            self.reset()
            return self.ZERO
        if measured is None or not all(math.isfinite(v) for v in (measured.left, measured.right)):
            self.reset()
            raise ValueError("wheel feedback requires a valid encoder sample")

        speeds = (measured.left, measured.right)
        if any(sign * speed < -self.MOVING for sign, speed in zip(directions, speeds)):
            self.reset()
            return self.ZERO

        if directions != self._directions:
            self._directions = directions
            self._started = now_ms
            self._last_motion = (now_ms, now_ms)
            self._assist = (directions == (1, -1) and abs(target_twist.linear) <= 0.002
                            and -0.18 <= target_twist.angular <= -0.075
                            and all(abs(speed) < self.MOVING for speed in speeds))

        moving = tuple(sign * speed >= self.MOVING for sign, speed in zip(directions, speeds))
        self._last_motion = tuple(now_ms if is_moving else previous
                                  for is_moving, previous in zip(moving, self._last_motion))
        age = now_ms - self._started
        for sign, last_motion in zip(directions, self._last_motion):
            if sign and now_ms - last_motion >= self.STALL_MS:
                self.reset()
                raise ValueError("wheel feedback detected a stalled commanded wheel")
        if self._assist and age >= self.ASSIST_CHECK_MS and not all(moving):
            self.reset()
            raise ValueError("paired clockwise start did not move both wheels")

        if all(moving):
            self._assist = False
        if self._assist and age < self.ASSIST_MS:
            # Cut the startup pulse as soon as either wheel hits its target,
            # even if the other wheel has yet to break away.
            below_target = all(sign * speed < abs(v) for v, speed, sign
                               in zip(requested, speeds, directions))
            if below_target:
                duty = min(self.ASSIST_DUTY, self.duty_cap)
                return DriveCommand(duty, -duty, target_twist)

        can_trim_up = all(active == 0 or rolling for active, rolling in zip(directions, moving))
        duties = []
        for i, (v, speed, sign) in enumerate(zip(requested, speeds, directions)):
            if not sign:
                duties.append(0.0)
                continue
            slope = (self.FORWARD if sign > 0 else self.REVERSE)[i]
            trim = 2200 * (abs(v) - sign * speed)
            # A lagging wheel cannot get extra duty until the demanded wheels
            # are moving. Overspeed can always reduce duty.
            trim = max(-self.MAX_TRIM, min(self.MAX_TRIM if can_trim_up else 0.0, trim))
            duties.append(sign * max(0.0, abs(v) * 1000 / slope + trim))

        peak = max(map(abs, duties))
        scale = min(1.0, self.duty_cap / peak) if peak else 1.0
        left, right = (round(duty * scale) for duty in duties)
        return DriveCommand(left, right, target_twist)
