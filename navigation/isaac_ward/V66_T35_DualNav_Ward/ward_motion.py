"""Motion limits shared by the ward profile, control graph and navigation."""

from dataclasses import dataclass
from math import isfinite
from typing import Mapping


@dataclass(frozen=True)
class MotionLimits:
    """Positive command magnitudes in m/s, rad/s and SI accelerations."""

    max_v: float
    max_w: float
    linear_acceleration: float = 0.30
    linear_deceleration: float = 0.50
    angular_acceleration: float = 0.80

    @classmethod
    def from_profile(cls, profile: Mapping[str, object]) -> "MotionLimits":
        values = {
            "max_v": profile["max_v"],
            "max_w": profile["max_w"],
            "linear_acceleration": profile.get("linear_acceleration", 0.30),
            "linear_deceleration": profile.get("linear_deceleration", 0.50),
            "angular_acceleration": profile.get("angular_acceleration", 0.80),
        }
        for name, value in values.items():
            if type(value) not in (int, float) or not isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
        return cls(**values)
