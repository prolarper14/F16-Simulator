"""Loads the detailed engine of an aircraft folder that has a `propulsion` subfolder.

Thrust comes straight from tables. Fuel flow is worked out here, once, for every altitude
and Mach number of those tables, from figures measured on the ground and in flight.

The idea behind the fuel flow: an engine only notices the air entering it. Double the
pressure of that air and everything doubles: airflow, thrust and fuel. Warmer air makes
the fuel burn hotter, so the engine must hold back. "delta" is the pressure of the
entering air and "theta" its temperature, both compared with sea level.

Aircraft folders without a `propulsion` subfolder use the simpler loader in aircraft_data.
"""

from math import sqrt
from pathlib import Path

from f22sim.contracts import ConfigError
from f22sim.contracts.units import STANDARD_GRAVITY_MPS2
from f22sim.physics.atmosphere import (
    HEAT_CAPACITY_RATIO,
    SEA_LEVEL_PRESSURE_PA,
    SEA_LEVEL_TEMPERATURE_K,
    standard_air,
)
from f22sim.physics.engine import EngineData
from f22sim.physics.tables import blend_rows, load_csv

_FOOT_M = 0.3048  # exact
_POUND_FORCE_N = 0.45359237 * STANDARD_GRAVITY_MPS2


def intake_recovery(mach: float) -> float:
    """The share of the available pressure that survives the trip down the intake.

    Up to Mach 1: all of it, as measured on an F-16 at Mach 0.95 (ICAS 2008-286, table 2).
    Above Mach 1 a shock wave stands in front of the F-16's simple fixed intake and wastes
    some. This is the textbook normal shock formula (for example in NACA Report 1135).
    """
    if mach <= 1.0:
        return 1.0
    g, square = HEAT_CAPACITY_RATIO, mach * mach
    squeeze = (g + 1.0) * square / ((g - 1.0) * square + 2.0)
    pressure_jump = (g + 1.0) / (2.0 * g * square - (g - 1.0))
    return squeeze ** (g / (g - 1.0)) * pressure_jump ** (1.0 / (g - 1.0))


def entering_air(altitude_m: float, mach: float) -> tuple[float, float]:
    """(delta, theta): pressure and temperature at the engine face / those at sea level."""
    air = standard_air(altitude_m)
    warming = 1.0 + 0.5 * (HEAT_CAPACITY_RATIO - 1.0) * mach * mach
    gain = warming ** (HEAT_CAPACITY_RATIO / (HEAT_CAPACITY_RATIO - 1.0))
    return (
        air.pressure_pa / SEA_LEVEL_PRESSURE_PA * gain * intake_recovery(mach),
        air.temperature_k / SEA_LEVEL_TEMPERATURE_K * warming,
    )


def load_propulsion(file, folder: Path) -> EngineData:
    """`file` is the opened aircraft.toml of aircraft_data."""

    def value(key: str, low: float, high: float) -> float:
        return file.value("engine", key, low, high)

    names = ("idle", "dry", "afterburner")
    tables = [load_csv(folder / "propulsion" / f"thrust_{name}_lbf.csv") for name in names]
    altitudes, machs = tables[0].row_points, tables[0].column_points()
    for table in tables[1:]:
        if table.row_points != altitudes or table.column_points() != machs:
            raise ConfigError(f"{table.path}: its inputs differ from those in {tables[0].path}")

    # Fuel burnt standing at sea level, in kg/s.
    dry = value("static_dry_thrust_lbf", 1, 1e6) * value("static_dry_fuel_lb_per_lbf_h", 0, 10)
    full = value("static_afterburner_thrust_lbf", 1, 1e6) * value(
        "static_afterburner_fuel_lb_per_lbf_h", 0, 10
    )
    idle = value("static_idle_fuel_lb_per_h", 0, 1e6)
    if not idle <= dry <= full:
        raise ConfigError(f"{file.path}: engine: fuel flow must rise from idle to afterburner")

    exponent = value("fuel_temperature_exponent_coefficient", 0, 10)
    coldest = value("coldest_intake_theta_fraction", 0.1, 1)
    in_flight = value("afterburner_fuel_in_flight_fraction", 0, 2)

    airflow_table = load_csv(folder / "propulsion" / "airflow.csv")
    if airflow_table.column_names != ("percent",):
        raise ConfigError(f"{airflow_table.path}: needs exactly one column, percent")
    if airflow_table.row_points[0] <= 0.0 or any(row[0] <= 0.0 for row in airflow_table.rows):
        raise ConfigError(f"{airflow_table.path}: every temperature and airflow must be positive")
    thetas = airflow_table.axis(airflow_table.row_points)

    def corrected_airflow(theta: float) -> float:
        return blend_rows(airflow_table.rows, *thetas.locate(theta))[0]

    at_sea_level = corrected_airflow(1.0)

    idle_flow, dry_flow, full_flow = [], [], []
    for altitude in altitudes:
        idle_row, dry_row, full_row = [], [], []
        for mach in machs:
            delta, theta = entering_air(altitude * _FOOT_M, mach)
            size = delta * sqrt(theta)
            held_back = max(theta, coldest)  # colder than this the fan is at its speed limit
            idle_row.append(idle * size)
            dry_row.append(dry * size * held_back**-exponent)
            # Afterburner fuel follows the airflow, because it burns the oxygen left over.
            airflow = delta / sqrt(theta) * corrected_airflow(theta) / at_sea_level
            share = 1.0 + (in_flight - 1.0) * min(mach / 0.8, 1.0)
            full_row.append(dry_row[-1] + (full - dry) * airflow * share)
        idle_flow.append(tuple(idle_row))
        dry_flow.append(tuple(dry_row))
        full_flow.append(tuple(full_row))

    to_newtons = _POUND_FORCE_N.__mul__
    return EngineData(
        altitude_m=tables[0].axis(altitudes, _FOOT_M),
        mach=tables[0].axis(machs),
        idle_n=tables[0].convert(to_newtons),
        dry_n=tables[1].convert(to_newtons),
        afterburner_n=tables[2].convert(to_newtons),
        spin_momentum_kgm2ps=value("spin_momentum_slugft2ps", -10000, 10000),
        idle_flow_kgps=tuple(idle_flow),
        dry_flow_kgps=tuple(dry_flow),
        afterburner_flow_kgps=tuple(full_flow),
        part_power_fuel_dip=value("part_power_fuel_dip_fraction", 0, 0.9),
        afterburner_rise_s=value("afterburner_rise_s", 0, 60),
    )
