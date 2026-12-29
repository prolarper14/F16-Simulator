"""Conversions for screens and files. Everything inside the simulator is SI."""

from math import degrees, radians

__all__ = [
    "degrees",
    "radians",
    "feet_to_metres",
    "metres_to_feet",
    "knots_to_mps",
    "mps_to_knots",
    "STANDARD_GRAVITY_MPS2",
]

STANDARD_GRAVITY_MPS2 = 9.80665  # exact by definition
_METRES_PER_FOOT = 0.3048  # exact by definition
_MPS_PER_KNOT = 1852.0 / 3600.0  # exact: 1852 m per nautical mile


def feet_to_metres(feet: float) -> float:
    return feet * _METRES_PER_FOOT


def metres_to_feet(metres: float) -> float:
    return metres / _METRES_PER_FOOT


def knots_to_mps(knots: float) -> float:
    return knots * _MPS_PER_KNOT


def mps_to_knots(mps: float) -> float:
    return mps / _MPS_PER_KNOT
