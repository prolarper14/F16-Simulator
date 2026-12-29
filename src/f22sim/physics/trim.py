"""Finds the pitch, power, tail and flap angle that hold steady level flight.

In level flight the nose points above the path by exactly alpha. Three things must
balance, and thrust acts along the nose, so they can be solved one after another:
    pitching moment = 0                          -> tail angle, for any given alpha
    force along body z = weight's share along z  -> alpha
    force along body x = weight's share along x  -> thrust, and so throttle
"""

from collections.abc import Callable
from math import cos, degrees, radians, sin
from typing import NamedTuple

from f22sim.physics.aerodynamics import Surfaces
from f22sim.physics.air_forces import air_forces
from f22sim.physics.aircraft_data import AircraftData
from f22sim.physics.atmosphere import Air
from f22sim.physics.engine import power_for_thrust

_ALPHA_STEP_RAD = radians(1.0)
_BISECTIONS = 60  # each halves the uncertainty; 60 reaches the limit of the numbers


class CannotTrim(Exception):
    """The message says why, in plain words."""


class LevelFlight(NamedTuple):
    alpha_rad: float
    tail_rad: float
    power: float
    flap_rad: float = 0.0


def find_level_flight(
    data: AircraftData,
    air: Air,
    altitude_m: float,
    airspeed_mps: float,
    mass_kg: float,
    gravity_mps2: float,
) -> LevelFlight:
    weight_n = mass_kg * gravity_mps2
    mach = airspeed_mps / air.speed_of_sound_mps

    def flap_for(alpha: float) -> float:
        if data.flap_schedule is None:
            return 0.0
        return data.leading_edge_flap.clamp(data.flap_schedule.angle_rad(alpha, mach))

    def pushes(alpha: float, tail: float) -> tuple[float, float, float]:
        """Forward force, downward force and pitching moment."""
        surfaces = Surfaces(tail=tail, leading_edge_flap=flap_for(alpha))
        (x_n, _, z_n), (_, pitch_nm, _) = air_forces(
            data.aero, air, airspeed_mps, alpha, 0.0, (0.0, 0.0, 0.0), surfaces
        )
        return x_n, z_n, pitch_nm

    def tail_for(alpha: float) -> float | None:
        limit = data.tail.limit_rad
        return _root(lambda tail: pushes(alpha, tail)[2], -limit, limit)

    def sinking_force(alpha: float) -> float | None:
        """None where the tail cannot balance the aircraft."""
        tail = tail_for(alpha)
        return None if tail is None else pushes(alpha, tail)[1] + weight_n * cos(alpha)

    # Search upwards from the lowest alpha, so we find the normal, unstalled solution.
    low = data.aero.alpha_rad.points[0]
    at_low = sinking_force(low)
    ever_balanced = at_low is not None
    alpha = None
    while alpha is None:
        high = min(low + _ALPHA_STEP_RAD, data.warnings.stall_alpha_rad)
        if high <= low:
            if not ever_balanced:
                raise CannotTrim("the tail cannot balance the aircraft")
            raise CannotTrim("it is too slow for the wing to carry its weight without stalling")
        at_high = sinking_force(high)
        ever_balanced = ever_balanced or at_high is not None
        if at_low is not None and at_high is not None:
            alpha = _root(sinking_force, low, high)
        low, at_low = high, at_high

    tail = tail_for(alpha)
    thrust_n = weight_n * sin(alpha) - pushes(alpha, tail)[0]
    power = power_for_thrust(data.engine, thrust_n, altitude_m, mach)
    if power is None:
        raise CannotTrim(
            f"it would need {thrust_n / 1000:.0f} kN of thrust (at {degrees(alpha):.1f} degrees "
            "angle of attack), which the engine cannot give without afterburner"
        )
    return LevelFlight(alpha, tail, power, flap_for(alpha))


def _root(function: Callable[[float], float], low: float, high: float) -> float | None:
    """Where the function crosses zero, by repeated halving; None if the ends agree in sign."""
    at_low, at_high = function(low), function(high)
    if at_low == 0.0:
        return low
    if (at_low > 0.0) == (at_high > 0.0):
        return None
    for _ in range(_BISECTIONS):
        middle = 0.5 * (low + high)
        if (function(middle) > 0.0) == (at_low > 0.0):
            low = middle
        else:
            high = middle
    return 0.5 * (low + high)
