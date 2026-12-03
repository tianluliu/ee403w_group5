"""Deployment gate for the measured physical recovery profile."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .recovery_geometry import AxleEnvelope


CHECKS = ("laser_targets_verified", "unobstructed_recovery_coverage_verified",
          "loaded_stopping_verified", "stop_and_watchdogs_verified",
          "motor_free_pipeline_verified")


@dataclass(frozen=True)
class ValidatedGeometry:
    envelope: AxleEnvelope
    forward_stop_m: float
    reverse_stop_m: float
    left_stop_rad: float
    right_stop_rad: float

    @property
    def footprint(self):
        e = self.envelope
        return [[e.front, e.left], [e.front, e.right], [e.rear, e.right], [e.rear, e.left]]

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        if data.get("deployment_approved") is not True or any(data.get(k) is not True for k in CHECKS):
            raise ValueError("Geometry deployment requires all physical checks and explicit approval")
        if not isinstance(data.get("evidence"), str) or not data["evidence"].strip():
            raise ValueError("Geometry deployment requires the controlled test recording reference")
        fields = ("rear", "front", "right", "left", "margin",
                  "forward_stop_m", "reverse_stop_m", "left_stop_rad", "right_stop_rad")
        values = [data[k] for k in fields]
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError("Geometry and measured stopping bounds must be finite numbers")
        if values[4] <= 0 or any(v < 0 for v in values[5:]):
            raise ValueError("Use a positive uncertainty margin and nonnegative stopping bounds")
        return cls(AxleEnvelope(*values[:5]), *values[5:])
