"""Jet engine: thrust from tables, the delay in changing power, and fuel use.

Power runs from 0 (idle) through 1 (full dry thrust) to 2 (full afterburner), as in the
contracts. The published model uses 0 to 100 percent with 50 as full dry thrust.
"""

from dataclasses import dataclass

from f22sim.physics.atmosphere import standard_air
from f22sim.physics.tables import Axis, lookup

FULL_DRY_POWER = 1.0
FULL_AFTERBURNER_POWER = 2.0
_PERCENT_PER_POWER = 50.0


@dataclass(frozen=True, slots=True)
class EngineData:
    altitude_m: Axis
    mach: Axis
    # Thrust tables in newtons, one row per altitude and one column per Mach number.
    idle_n: tuple[tuple[float, ...], ...]
    dry_n: tuple[tuple[float, ...], ...]
    afterburner_n: tuple[tuple[float, ...], ...]
    spin_momentum_kgm2ps: float
    # Fuel flow, in the simple form: a fixed amount per newton of thrust per second.
    dry_fuel_kg_per_ns: float = 0.0
    afterburner_fuel_kg_per_ns: float = 0.0
    idle_fuel_fraction: float = 0.0  # idle fuel flow compared with full dry thrust
    # Fuel flow, in the detailed form: tables in kg/s like the thrust tables. Used if present.
    idle_flow_kgps: tuple[tuple[float, ...], ...] | None = None
    dry_flow_kgps: tuple[tuple[float, ...], ...] | None = None
    afterburner_flow_kgps: tuple[tuple[float, ...], ...] | None = None
    # At part power an engine burns less than a straight line from idle to full dry power
    # suggests. At power x the flow lies this share of x (1 - x) below that line.
    part_power_fuel_dip: float = 0.0
    # Shortest time for the afterburner to go from lighting to full; 0 means no limit.
    afterburner_rise_s: float = 0.0


def commanded_power(throttle: float, afterburner: bool) -> float:
    """The afterburner works only at full throttle, and is either off or full."""
    throttle = max(0.0, min(1.0, throttle))
    return FULL_AFTERBURNER_POWER if afterburner and throttle >= 1.0 else throttle


def power_rate(power: float, commanded: float, afterburner_rise_s: float = 0.0) -> float:
    """How fast power changes, per second (Stevens & Lewis; NASA TP-1538 figure 66).

    A jet engine must spin up, so large increases from low power are slow (about 10
    seconds' lag) and small ones quick (1 second). Crossing full dry thrust in either
    direction goes through an intermediate target of 60 or 40 percent.

    So the afterburner lights only once the engine has reached full dry power. The
    published model then jumps to full afterburner in a fraction of a second. A real one
    lights in stages, one ring of flame after another, which `afterburner_rise_s` represents.
    """
    now, wanted = power * _PERCENT_PER_POWER, commanded * _PERCENT_PER_POWER
    if now >= 50.0:
        speed = 5.0
        if wanted < 50.0:
            wanted = 40.0
    else:
        if wanted >= 50.0:
            wanted = 60.0
        gap = wanted - now
        speed = 1.0 if gap <= 25.0 else 0.1 if gap >= 50.0 else 1.9 - 0.036 * gap
    rate = speed * (wanted - now) / _PERCENT_PER_POWER
    if afterburner_rise_s > 0.0 and power >= FULL_DRY_POWER:
        return min(rate, 1.0 / afterburner_rise_s)
    return rate


def thrust_and_fuel_flow(
    data: EngineData, power: float, altitude_m: float, mach: float
) -> tuple[float, float]:
    """Net thrust in newtons and fuel flow in kg/s.

    Idle thrust can be negative: at speed the intake drags more than the jet pushes.
    Above its tables the simple engine keeps its last values. The detailed one weakens
    with the air pressure, down to nothing.
    """
    top_m = data.altitude_m.points[-1]
    if altitude_m > top_m and data.dry_flow_kgps is not None:
        thinner = standard_air(altitude_m).pressure_pa / standard_air(top_m).pressure_pa
        thrust_n, flow = thrust_and_fuel_flow(data, power, top_m, mach)
        return thrust_n * thinner, flow * thinner
    i, row_fraction = data.altitude_m.locate(altitude_m)
    j, column_fraction = data.mach.locate(mach)
    dry_n = lookup(data.dry_n, i, row_fraction, j, column_fraction)
    if data.dry_flow_kgps is not None:
        dry_flow = lookup(data.dry_flow_kgps, i, row_fraction, j, column_fraction)
    else:
        dry_flow = data.dry_fuel_kg_per_ns * dry_n
    if power < FULL_DRY_POWER:
        idle_n = lookup(data.idle_n, i, row_fraction, j, column_fraction)
        if data.idle_flow_kgps is not None:
            idle_flow = lookup(data.idle_flow_kgps, i, row_fraction, j, column_fraction)
        else:
            idle_flow = data.idle_fuel_fraction * dry_flow
        burnt = power * (1.0 - data.part_power_fuel_dip * (1.0 - power))
        return idle_n + (dry_n - idle_n) * power, idle_flow + (dry_flow - idle_flow) * burnt
    full_n = lookup(data.afterburner_n, i, row_fraction, j, column_fraction)
    if data.afterburner_flow_kgps is not None:
        full_flow = lookup(data.afterburner_flow_kgps, i, row_fraction, j, column_fraction)
    else:
        full_flow = data.afterburner_fuel_kg_per_ns * full_n
    extra = power - FULL_DRY_POWER
    return dry_n + (full_n - dry_n) * extra, dry_flow + (full_flow - dry_flow) * extra


def power_for_thrust(
    data: EngineData, thrust_n: float, altitude_m: float, mach: float
) -> float | None:
    """The dry power giving this thrust, or None if idle gives more or full dry power less."""
    idle_n, _ = thrust_and_fuel_flow(data, 0.0, altitude_m, mach)
    dry_n, _ = thrust_and_fuel_flow(data, FULL_DRY_POWER, altitude_m, mach)
    if not idle_n <= thrust_n <= dry_n or idle_n == dry_n:
        return None
    return (thrust_n - idle_n) / (dry_n - idle_n)
