"""Encoder odometry with signed rollover and explicit MCU reset detection."""

import math
from dataclasses import dataclass

from .bridge import EncoderSnapshot
from .config import RobotConfig
from .kinematics import WheelSpeeds, wheel_speeds_to_twist

_COUNTER_MODULUS = 1 << 32


def signed_delta(current: int, previous: int) -> int:
    half = _COUNTER_MODULUS // 2
    return (current - previous + half) % _COUNTER_MODULUS - half


@dataclass(frozen=True)
class Odometry:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    left_delta: int = 0
    right_delta: int = 0
    left_mps: float = 0.0
    right_mps: float = 0.0
    linear_mps: float = 0.0
    angular_rps: float = 0.0


class EncoderOdometry:
    def __init__(self, cfg: RobotConfig):
        cfg.require_complete("physical_odometry")
        self._metres_per_count = 2 * math.pi * cfg.drivetrain.wheel_radius_m / cfg.encoders.counts_per_wheel_rev
        self._track = cfg.drivetrain.track_width_m
        self._left_sign = cfg.encoders.left_sign
        self._right_sign = cfg.encoders.right_sign
        self._previous = None
        self.pose = Odometry()

    def update(self, sample: EncoderSnapshot, host_ms: int) -> Odometry | None:
        """Return None on a duplicate time; raise if a discontinuity needs operator review."""
        previous = self._previous
        if previous is None:
            self._previous = (sample, host_ms)
            return self.pose
        prior, prior_host_ms = previous
        dt_ms = (sample.uptime_ms - prior.uptime_ms) % _COUNTER_MODULUS
        # Ordinary rollover has a small forward modular delta. A reboot usually
        # gives a very large one. A large sampling gap also invalidates odometry.
        host_gap = host_ms - prior_host_ms
        if host_gap > 1000 or abs(dt_ms - host_gap) > 150:
            raise ValueError("MCU clock discontinuity or odometry sample gap; restart physical bringup")
        if dt_ms == 0:
            return None
        left = signed_delta(sample.left_count, prior.left_count) * self._left_sign
        right = signed_delta(sample.right_count, prior.right_count) * self._right_sign
        self._previous = (sample, host_ms)
        left_m = left * self._metres_per_count
        right_m = right * self._metres_per_count
        arc = wheel_speeds_to_twist(WheelSpeeds(left_m, right_m), self._track)
        half_turn = arc.angular / 2
        distance = arc.linear * (math.sin(half_turn) / half_turn if half_turn else 1.0)
        x, y, yaw = self.pose.x, self.pose.y, self.pose.yaw
        seconds = dt_ms / 1000
        self.pose = Odometry(
            x + distance * math.cos(yaw + half_turn),
            y + distance * math.sin(yaw + half_turn),
            math.remainder(yaw + arc.angular, 2 * math.pi),
            left, right, left_m / seconds, right_m / seconds,
            arc.linear / seconds, arc.angular / seconds,
        )
        return self.pose
