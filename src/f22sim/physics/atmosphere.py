"""The International Standard Atmosphere: air on an average day, up to 32 km.

Air temperature falls steadily up to 11 km, is constant up to 20 km and then rises
slowly. Pressure at any height is the weight of the air above it, which gives one
formula where the temperature changes and another where it does not.

Constants: U.S. Standard Atmosphere 1976 (NASA-TM-X-74335), identical to the
international standard below 32 km. https://ntrs.nasa.gov/citations/19770009539
"""

from math import exp, sqrt
from typing import NamedTuple

from f22sim.contracts.units import STANDARD_GRAVITY_MPS2

SEA_LEVEL_TEMPERATURE_K = 288.15
SEA_LEVEL_PRESSURE_PA = 101325.0
TEMPERATURE_DROP_K_PER_M = 0.0065
TROPOPAUSE_M = 11000.0  # where the temperature stops falling
GAS_CONSTANT_J_PER_KG_K = 8314.32 / 28.9644  # universal gas constant / molar mass of air
HEAT_CAPACITY_RATIO = 1.4
STRATOSPHERE_WARMING_M = 20000.0  # where the temperature starts to rise
TEMPERATURE_RISE_K_PER_M = 0.001
STANDARD_TOP_M = 32000.0  # the end of that layer, and of this model

_PRESSURE_POWER = STANDARD_GRAVITY_MPS2 / (GAS_CONSTANT_J_PER_KG_K * TEMPERATURE_DROP_K_PER_M)
_TROPOPAUSE_TEMPERATURE_K = SEA_LEVEL_TEMPERATURE_K - TEMPERATURE_DROP_K_PER_M * TROPOPAUSE_M
_TROPOPAUSE_PRESSURE_PA = (
    SEA_LEVEL_PRESSURE_PA * (_TROPOPAUSE_TEMPERATURE_K / SEA_LEVEL_TEMPERATURE_K) ** _PRESSURE_POWER
)
_UPPER_SCALE_HEIGHT_M = GAS_CONSTANT_J_PER_KG_K * _TROPOPAUSE_TEMPERATURE_K / STANDARD_GRAVITY_MPS2


# The two layers above 20 km: warming up to 32 km, then held constant so that any height is safe.
_WARMING_PRESSURE_PA = _TROPOPAUSE_PRESSURE_PA * exp(
    (TROPOPAUSE_M - STRATOSPHERE_WARMING_M) / _UPPER_SCALE_HEIGHT_M
)
_WARMING_PRESSURE_POWER = STANDARD_GRAVITY_MPS2 / (
    GAS_CONSTANT_J_PER_KG_K * TEMPERATURE_RISE_K_PER_M
)
_TOP_TEMPERATURE_K = _TROPOPAUSE_TEMPERATURE_K + TEMPERATURE_RISE_K_PER_M * (
    STANDARD_TOP_M - STRATOSPHERE_WARMING_M
)
_TOP_PRESSURE_PA = (
    _WARMING_PRESSURE_PA
    * (_TROPOPAUSE_TEMPERATURE_K / _TOP_TEMPERATURE_K) ** _WARMING_PRESSURE_POWER
)
_TOP_SCALE_HEIGHT_M = GAS_CONSTANT_J_PER_KG_K * _TOP_TEMPERATURE_K / STANDARD_GRAVITY_MPS2


class Air(NamedTuple):
    temperature_k: float
    pressure_pa: float
    density_kgpm3: float
    speed_of_sound_mps: float


def standard_air(altitude_m: float) -> Air:
    """Air at a height above sea level.

    Below sea level it is sea-level air. Above 32 km the temperature is simply held: not
    the true standard, but smooth and safely thinning to nothing.
    The warming above 20 km was added in M4, so every aircraft, f16_validation included,
    behaves slightly differently up there than in M2. Up to 20 km nothing changed.
    Heights are treated as geopotential, which matches our constant gravity.
    """
    if altitude_m < TROPOPAUSE_M:
        temperature_k = SEA_LEVEL_TEMPERATURE_K - TEMPERATURE_DROP_K_PER_M * max(altitude_m, 0.0)
        pressure_pa = (
            SEA_LEVEL_PRESSURE_PA * (temperature_k / SEA_LEVEL_TEMPERATURE_K) ** _PRESSURE_POWER
        )
    elif altitude_m > STANDARD_TOP_M:
        temperature_k = _TOP_TEMPERATURE_K
        pressure_pa = _TOP_PRESSURE_PA * exp((STANDARD_TOP_M - altitude_m) / _TOP_SCALE_HEIGHT_M)
    elif altitude_m > STRATOSPHERE_WARMING_M:
        temperature_k = _TROPOPAUSE_TEMPERATURE_K + TEMPERATURE_RISE_K_PER_M * (
            altitude_m - STRATOSPHERE_WARMING_M
        )
        pressure_pa = (
            _WARMING_PRESSURE_PA
            * (_TROPOPAUSE_TEMPERATURE_K / temperature_k) ** _WARMING_PRESSURE_POWER
        )
    else:
        temperature_k = _TROPOPAUSE_TEMPERATURE_K
        pressure_pa = _TROPOPAUSE_PRESSURE_PA * exp(
            (TROPOPAUSE_M - altitude_m) / _UPPER_SCALE_HEIGHT_M
        )
    return Air(
        temperature_k,
        pressure_pa,
        pressure_pa / (GAS_CONSTANT_J_PER_KG_K * temperature_k),
        sqrt(HEAT_CAPACITY_RATIO * GAS_CONSTANT_J_PER_KG_K * temperature_k),
    )
