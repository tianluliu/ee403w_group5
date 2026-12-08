"""Speed and stopping approval for the manual launch; V5 geometry stays separate."""

from dataclasses import dataclass, replace
import json
import math
from pathlib import Path


CHECKS = ("loaded_stopping_verified", "encoder_tracking_verified", "mapping_verified",
          "power_verified", "watchdogs_verified", "directional_clearance_verified")


@dataclass(frozen=True)
class ManualSpeed:
    forward: float = 0.05
    reverse: float = 0.04
    angular: float = 0.4
    stops: tuple = ()

    @classmethod
    def load(cls, path, *, commissioning=False):
        if not path:
            if commissioning:
                raise ValueError("speed validation requires a separate commissioning profile")
            return cls()
        data = json.loads(Path(path).read_text())
        if data.get("drive_control") != "wheel-feedback-v5":
            raise ValueError("manual speed profile must use wheel-feedback-v5")
        if commissioning:
            if data.get("deployment_approved") is not False:
                raise ValueError("commissioning requires an explicitly unapproved speed profile")
        elif data.get("deployment_approved") is not True or (
                any(data.get(key) is not True for key in CHECKS)
                or not isinstance(data.get("evidence"), str) or not data["evidence"].strip()):
            raise ValueError("higher speeds require physical evidence and explicit deployment approval")
        caps = tuple(data.get(key) for key in ("forward_mps", "reverse_mps", "angular_rps"))
        for value, low, high in zip(caps, (0.05, 0.04, 0.4), (0.14, 0.12, 0.75)):
            if type(value) not in (float, int) or not low <= value <= high:
                raise ValueError("manual speed limit outside the V5 commissioning range")
        stops = tuple(data.get(key) for key in
                      ("forward_stop_m", "reverse_stop_m", "left_stop_rad", "right_stop_rad"))
        floors = (0.60, 0.50, 1.60, 1.60) if commissioning else (0.0, 0.0, 0.0, 0.0)
        if any(type(value) not in (float, int) or not math.isfinite(value) or value < floor
               for value, floor in zip(stops, floors)) or max(stops[2:]) > math.pi:
            raise ValueError("manual speed profile has invalid stopping bounds")
        return cls(*caps, stops)

    def apply_stops(self, geometry):
        if not self.stops:
            return geometry
        if any(new < old for new, old in zip(self.stops, (
                geometry.forward_stop_m, geometry.reverse_stop_m,
                geometry.left_stop_rad, geometry.right_stop_rad))):
            raise ValueError("manual speed profile cannot reduce approved V5 stopping bounds")
        return replace(geometry, forward_stop_m=self.stops[0], reverse_stop_m=self.stops[1],
                       left_stop_rad=self.stops[2], right_stop_rad=self.stops[3])
