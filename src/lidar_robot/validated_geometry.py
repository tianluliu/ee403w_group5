"""Deployment gate for the measured physical recovery profile."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .recovery_geometry import AxleEnvelope
from .wheel_feedback import FEEDBACK_PROFILE


CHECKS = ("laser_targets_verified", "unobstructed_recovery_coverage_verified",
          "loaded_stopping_verified", "stop_and_watchdogs_verified",
          "motor_free_pipeline_verified")
HARD_STOP_DIRECTIONS = ("forward", "backward", "rotate_left", "rotate_right", "stopped", "fallback")


@dataclass(frozen=True)
class ValidatedGeometry:
    envelope: AxleEnvelope
    forward_stop_m: float
    reverse_stop_m: float
    left_stop_rad: float
    right_stop_rad: float
    drive_control: str = "open-loop"

    @property
    def footprint(self):
        e = self.envelope
        return [[e.front, e.left], [e.front, e.right], [e.rear, e.right], [e.rear, e.left]]

    def hard_stop_polygons(self, stop, *, retain_legacy=True):
        """Build signed braking envelopes, retaining legacy coverage by default."""
        envelope = self.envelope
        bounds = {
            "forward": envelope.straight_bounds(0.0, self.forward_stop_m),
            "backward": envelope.straight_bounds(-0.0, self.reverse_stop_m),
            "rotate_left": envelope.rotation_bounds(self.left_stop_rad),
            "rotate_right": envelope.rotation_bounds(-self.right_stop_rad),
            "stopped": envelope.straight_bounds(0.0, 0.0),
        }
        bounds["fallback"] = (
            min(b[0] for b in bounds.values()), max(b[1] for b in bounds.values()),
            min(b[2] for b in bounds.values()), max(b[3] for b in bounds.values()),
        )
        polygons = {}
        for direction in HARD_STOP_DIRECTIONS:
            rear, front, right, left = bounds[direction]
            if retain_legacy or direction in ("stopped", "fallback"):
                xs, ys = zip(*json.loads(stop[direction]["points"]))
                rear, front = min(rear, min(xs)), max(front, max(xs))
                right, left = min(right, min(ys)), max(left, max(ys))
            polygons[direction] = json.dumps([[front, left], [front, right],
                                             [rear, right], [rear, left]])
        return polygons

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        if data.get("deployment_approved") is not True or any(data.get(k) is not True for k in CHECKS):
            raise ValueError("Geometry deployment requires all physical checks and explicit approval")
        if not isinstance(data.get("evidence"), str) or not data["evidence"].strip():
            raise ValueError("Geometry deployment requires the controlled test recording reference")
        fields = ("rear", "front", "right", "left", "margin",
                  "forward_stop_m", "reverse_stop_m", "left_stop_rad", "right_stop_rad")
        values = [data.get(k) for k in fields]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError("Geometry and measured stopping bounds must be finite numbers")
        if values[4] <= 0 or any(v < 0 for v in values[5:]):
            raise ValueError("Use a positive uncertainty margin and nonnegative stopping bounds")
        if any(v > math.pi for v in values[-2:]):
            raise ValueError("Measured stopping yaw exceeds the supported angular envelope")
        drive_control = data.get("drive_control", "open-loop")
        if drive_control not in ("open-loop", FEEDBACK_PROFILE):
            raise ValueError("Unknown geometry profile drive control")
        return cls(AxleEnvelope(*values[:5]), *values[5:], drive_control)
