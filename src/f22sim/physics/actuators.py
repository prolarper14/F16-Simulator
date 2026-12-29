"""The motors that move the control surfaces: they cannot jump to a new angle."""

from dataclasses import dataclass
from math import exp


@dataclass(frozen=True, slots=True)
class Actuator:
    limit_rad: float
    rate_limit_radps: float
    lag_s: float  # time to cover about two thirds of a small movement
    lower_limit_rad: float | None = None  # None: as far down as up

    def clamp(self, angle_rad: float) -> float:
        low = -self.limit_rad if self.lower_limit_rad is None else self.lower_limit_rad
        return max(low, min(self.limit_rad, angle_rad))

    def move(self, position_rad: float, request_rad: float, dt_s: float) -> float:
        """The new angle after dt_s. Small movements ease in; large ones hit the speed limit."""
        wanted = (self.clamp(request_rad) - position_rad) * (1.0 - exp(-dt_s / self.lag_s))
        farthest = self.rate_limit_radps * dt_s
        return self.clamp(position_rad + max(-farthest, min(farthest, wanted)))
