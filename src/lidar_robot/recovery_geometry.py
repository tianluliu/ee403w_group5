"""Conservative swept-envelope checks in the driven-axle frame."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AxleEnvelope:
    """Axis-aligned bounds of the complete rigid footprint, including caster."""

    rear: float
    front: float
    right: float
    left: float
    margin: float

    def __post_init__(self):
        if not (all(map(math.isfinite, (self.rear, self.front, self.right, self.left, self.margin)))
                and self.rear <= 0 < self.front and self.right < 0 < self.left and self.margin >= 0):
            raise ValueError("invalid axle-relative envelope")

    @property
    def clearance_radius(self):
        return math.hypot(max(-self.rear, self.front) + self.margin,
                          max(-self.right, self.left) + self.margin)

    def straight_bounds(self, displacement, stopping_distance):
        """Return x/y bounds covering the body, commanded travel and stopping."""
        travel = math.copysign(abs(displacement) + stopping_distance, displacement)
        return (self.rear - self.margin + min(0.0, travel),
                self.front + self.margin + max(0.0, travel),
                self.right - self.margin, self.left + self.margin)

    def contains(self, x, y, *, extra=0.0):
        pad = self.margin + extra
        return self.rear - pad <= x <= self.front + pad and self.right - pad <= y <= self.left + pad

    def reverse_clear(self, points, distance, stopping_distance):
        rear, front, right, left = self.straight_bounds(-distance, stopping_distance)
        return not any(rear <= x <= front and right <= y <= left for x, y in points)

    def rotation_clear(self, points, angle, stopping_angle):
        end = math.copysign(abs(angle) + stopping_angle, angle)
        steps = max(1, math.ceil(abs(end) / 0.02))
        # Inflate each sampled pose to cover the continuous motion between samples.
        pad = self.clearance_radius * abs(end) / (2 * steps)
        for i in range(steps + 1):
            theta = end * i / steps
            c, s = math.cos(theta), math.sin(theta)
            if any(self.contains(c*x + s*y, -s*x + c*y, extra=pad) for x, y in points):
                return False
        return True


@dataclass(frozen=True)
class EscapeChoice:
    kind: str
    extent: float


def choose_escape(envelope, points, *, fresh, stopping_distance, stopping_angle,
                  rejected=(), allowed=("reverse", "left", "right"), max_reverse=0.15,
                  right_stopping_angle=None):
    """Choose a bounded maneuver from already transformed, coverage-checked points."""
    if (not fresh or not points or not all(math.isfinite(x) and math.isfinite(y) for x, y in points)
            or not math.isfinite(stopping_distance) or stopping_distance < 0
            or not math.isfinite(stopping_angle) or stopping_angle < 0):
        return None, "stale or invalid clearance telemetry"
    if "reverse" in allowed and "reverse" not in rejected:
        for distance in sorted({min(max_reverse, d) for d in (0.15, 0.10, 0.05)}, reverse=True):
            if distance > 0 and envelope.reverse_clear(points, distance, stopping_distance):
                return EscapeChoice("reverse", distance), ""
    for kind, angle in (("left", 0.35), ("right", -0.35)):
        stop = right_stopping_angle if kind == "right" and right_stopping_angle is not None else stopping_angle
        if kind in allowed and kind not in rejected and envelope.rotation_clear(points, angle, stop):
            return EscapeChoice(kind, angle), ""
    reason = "insufficient rear clearance and both rotation sweeps obstructed"
    if rejected:
        reason += "; previously failed maneuvers excluded"
    return None, reason


def meaningful_displacement(before, after):
    """Apply the physical progress thresholds to two axle odometry poses."""
    return (math.hypot(after[0] - before[0], after[1] - before[1]) > 0.02
            or abs(math.remainder(after[2] - before[2], math.tau)) > 0.15)
