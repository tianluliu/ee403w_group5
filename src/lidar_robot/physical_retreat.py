"""Distance, time and progress bounds for a straight physical backup."""

from dataclasses import dataclass
from enum import Enum
import math


MAX_DISTANCE_M = 0.20
MAX_SPEED_MPS = 0.03
MAX_TIME_S = 15.0
PROGRESS_TIME_S = 3.0
PROGRESS_DISTANCE_M = 0.01


class RetreatStatus(Enum):
    RUNNING = "running"
    SUCCEEDED = "distance reached"
    CANCELED = "canceled"
    TIMEOUT = "time allowance exceeded"
    NO_PROGRESS = "no measured reverse progress"
    ODOM_UNAVAILABLE = "stale or invalid odometry"
    AUTHORIZATION_LOST = "physical fault or autonomous lease unavailable"
    CLEARANCE_LOST = "stale scan/TF or insufficient swept clearance"
    TURN_TIMEOUT = "insufficient measured turn progress before deadline"
    TURN_NO_PROGRESS = "no measured turn progress"
    TURN_SUCCEEDED = "turn angle reached"
    EXCURSION = "odometry excursion exceeded retreat bound"


@dataclass(frozen=True)
class RetreatLimits:
    distance_m: float
    speed_mps: float
    time_s: float

    def __post_init__(self):
        if not (0 < self.distance_m <= MAX_DISTANCE_M and
                0 < self.speed_mps <= MAX_SPEED_MPS and 0 < self.time_s <= MAX_TIME_S):
            raise ValueError("backup goal exceeds physical distance, speed or time limits")


class PhysicalRetreat:
    def __init__(self, limits: RetreatLimits, start: tuple[float, float, float], now: float):
        self.limits = limits
        self._start = start
        self.started = now
        self.distance_m = 0.0
        self._progress_at = now
        self._progress_distance = 0.0
        self.status = RetreatStatus.RUNNING

    def step(self, now, pose, *, authorized, canceled=False) -> float:
        """Return the desired x velocity. Every terminal state returns zero."""
        if self.status != RetreatStatus.RUNNING:
            return 0.0
        if canceled:
            self.status = RetreatStatus.CANCELED
        elif not authorized:
            self.status = RetreatStatus.AUTHORIZATION_LOST
        elif pose is None:
            self.status = RetreatStatus.ODOM_UNAVAILABLE
        elif now - self.started >= self.limits.time_s:
            self.status = RetreatStatus.TIMEOUT
        else:
            x, y, yaw = self._start
            dx, dy = x - pose[0], y - pose[1]
            self.distance_m = max(0.0, dx * math.cos(yaw) + dy * math.sin(yaw))
            if math.hypot(dx, dy) > self.limits.distance_m + 0.02:
                self.status = RetreatStatus.EXCURSION
            elif self.distance_m >= self.limits.distance_m:
                self.status = RetreatStatus.SUCCEEDED
            elif self.distance_m - self._progress_distance >= PROGRESS_DISTANCE_M:
                self._progress_at, self._progress_distance = now, self.distance_m
            elif now - self._progress_at >= PROGRESS_TIME_S:
                self.status = RetreatStatus.NO_PROGRESS
        return -self.limits.speed_mps if self.status == RetreatStatus.RUNNING else 0.0


class PhysicalTurn:
    """Bounded signed turn for the geometry-aware recovery endpoint."""

    def __init__(self, angle, start, now, time_s):
        self.angle = angle
        self.start = start
        self.started = now
        self.time_s = min(time_s, 7.0)
        self.distance_m = 0.0  # BackUp feedback remains translation-only.
        self.progress_rad = 0.0
        self._progress_at = now
        self._progress_angle = 0.0
        self.status = RetreatStatus.RUNNING

    def step(self, now, pose, *, authorized, canceled=False):
        if self.status != RetreatStatus.RUNNING:
            return 0.0
        if canceled:
            self.status = RetreatStatus.CANCELED
        elif not authorized:
            self.status = RetreatStatus.AUTHORIZATION_LOST
        elif pose is None:
            self.status = RetreatStatus.ODOM_UNAVAILABLE
        elif now - self.started >= self.time_s:
            self.status = RetreatStatus.TURN_TIMEOUT
        elif math.hypot(pose[0] - self.start[0], pose[1] - self.start[1]) > 0.02:
            self.status = RetreatStatus.EXCURSION
        else:
            delta = math.remainder(pose[2] - self.start[2], math.tau)
            self.progress_rad = max(0.0, math.copysign(1.0, self.angle) * delta)
            if self.progress_rad >= abs(self.angle):
                self.status = RetreatStatus.TURN_SUCCEEDED
            elif self.progress_rad - self._progress_angle >= 0.05:
                self._progress_at, self._progress_angle = now, self.progress_rad
            elif now - self._progress_at >= PROGRESS_TIME_S:
                self.status = RetreatStatus.TURN_NO_PROGRESS
        return math.copysign(0.4, self.angle) if self.status == RetreatStatus.RUNNING else 0.0
