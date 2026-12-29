"""Calibrated airspeed, for every instrument that shows it."""

from math import sqrt

_KNOTS_PER_MPS = 3600 / 1852  # exact by definition
_SEA_LEVEL_PA = 101325.0  # published: International Standard Atmosphere
_SEA_LEVEL_SOUND_MPS = 340.294  # published: International Standard Atmosphere


def _impact_pressure_ratio(mach: float) -> float:
    """Extra pressure in the pitot tube, divided by the still-air pressure (textbook formula)."""
    if mach <= 1.0:
        return (1.0 + 0.2 * mach * mach) ** 3.5 - 1.0
    # A shock wave stands in front of the tube: Rayleigh's formula.
    m2 = mach * mach
    return 166.9216 * m2**3.5 / (7.0 * m2 - 1.0) ** 2.5 - 1.0


def calibrated_airspeed_knots(dynamic_pressure_pa: float, mach: float) -> float:
    """What a perfect airspeed dial reads. It is less than the true speed when high up."""
    if mach < 0.02:
        return sqrt(max(2.0 * dynamic_pressure_pa / 1.225, 0.0)) * _KNOTS_PER_MPS
    pressure_pa = dynamic_pressure_pa / (0.7 * mach * mach)
    ratio = _impact_pressure_ratio(mach) * pressure_pa / _SEA_LEVEL_PA
    dial_mach = sqrt(5.0 * ((ratio + 1.0) ** (2.0 / 7.0) - 1.0))
    if dial_mach > 1.0:  # turn Rayleigh's formula round, step by step
        for _ in range(8):
            shock = 1.0 - 1.0 / (7.0 * dial_mach * dial_mach)
            dial_mach = 0.881285 * sqrt((ratio + 1.0) * shock**2.5)
    return dial_mach * _SEA_LEVEL_SOUND_MPS * _KNOTS_PER_MPS
