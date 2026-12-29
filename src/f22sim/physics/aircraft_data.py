"""Loads one folder of config/aircraft, checks it, and converts it to SI.

The files keep the units and signs of the published sources, so they can be compared
with them directly. This file and tunnel_data.py are the only places where either is
converted.
"""

import tomllib
from collections.abc import Sequence
from dataclasses import dataclass, replace
from math import inf, isfinite, radians
from pathlib import Path

from f22sim.contracts import ConfigError
from f22sim.contracts.units import STANDARD_GRAVITY_MPS2
from f22sim.physics.actuators import Actuator
from f22sim.physics.aerodynamics import DAMPING_COLUMNS, AeroData
from f22sim.physics.engine import EngineData
from f22sim.physics.mass_properties import FuelLoad, load_weights
from f22sim.physics.propulsion_data import load_propulsion
from f22sim.physics.rigid_body import Inertia
from f22sim.physics.tables import TAGS, load_csv
from f22sim.physics.tunnel_aerodynamics import TunnelAeroData
from f22sim.physics.tunnel_data import load_beyond, load_tunnel_aero

_FOOT_M = 0.3048  # exact
_POUND_KG = 0.45359237  # exact
_POUND_FORCE_N = _POUND_KG * STANDARD_GRAVITY_MPS2
_SLUG_KG = _POUND_FORCE_N / _FOOT_M  # one pound-force accelerates it at 1 ft/s2

# A setting's name ends in its unit. Longer endings come first, so "_slugft2" is not "_ft2".
_UNITS = {
    "_lb_per_h": _POUND_KG / 3600.0,
    "_lbf": _POUND_FORCE_N,
    "_lb": _POUND_KG,
    "_lb_per_lbf_h": _POUND_KG / (_POUND_FORCE_N * 3600.0),
    "_slugft2ps": _SLUG_KG * _FOOT_M**2,
    "_slugft2": _SLUG_KG * _FOOT_M**2,
    "_slug": _SLUG_KG,
    "_ft2": _FOOT_M**2,
    "_ft": _FOOT_M,
    "_degps": radians(1.0),
    "_per_deg": 1.0 / radians(1.0),
    "_deg": radians(1.0),
    "_kg": 1.0,
    "_m": 1.0,
    "_s": 1.0,
    "_g": 1.0,
    "_fraction": 1.0,
    "_coefficient": 1.0,
}


@dataclass(frozen=True, slots=True)
class WarningLimits:
    stall_alpha_rad: float
    max_load_factor_g: float
    min_load_factor_g: float
    low_fuel_kg: float
    ground_height_m: float
    ground_time_s: float


@dataclass(frozen=True, slots=True)
class FlapSchedule:
    """Where the leading-edge flap settles in steady flight (NASA TP-1538, appendix A)."""

    per_alpha: float
    per_pressure_rad: float
    offset_rad: float

    def angle_rad(self, alpha_rad: float, mach: float) -> float:
        pressure_ratio = 0.7 * mach * mach  # dynamic divided by static pressure
        return self.per_alpha * alpha_rad - self.per_pressure_rad * pressure_ratio + self.offset_rad


@dataclass(frozen=True, slots=True)
class AircraftData:
    folder: Path
    mass_without_fuel_kg: float
    inertia: Inertia
    aero: AeroData | TunnelAeroData
    engine: EngineData
    tail: Actuator
    aileron: Actuator
    rudder: Actuator
    warnings: WarningLimits
    # None: the aircraft model does not have these.
    leading_edge_flap: Actuator | None = None
    flap_schedule: FlapSchedule | None = None
    speed_brake: Actuator | None = None
    # Each tail half turns by this share of the aileron angle. Their effect is already in
    # the aileron tables.
    tail_per_aileron: float = 0.0
    fuel: FuelLoad | None = None  # None: the inertia ignores the fuel


class _TaggedFile:
    """aircraft.toml, in which every value states its origin."""

    def __init__(self, path: Path) -> None:
        self.path = path
        try:
            with path.open("rb") as file:
                self._data = tomllib.load(file)
        except OSError as error:
            raise ConfigError(f"{path}: cannot read this file ({error.strerror})") from error
        except ValueError as error:  # bad TOML, not text, or an absurdly long number
            raise ConfigError(f"{path}: not valid TOML: {error}") from error
        self._sources = self._data.pop("sources", {})
        if not isinstance(self._sources, dict):
            raise ConfigError(f"{path}: sources must be a section, written [sources]")
        self._used: set[tuple[str, str]] = set()

    def value(self, section: str, key: str, low: float, high: float) -> float:
        """One number in SI. The limits are in the units of the file."""
        where = f"{self.path}: {section}.{key}"
        table = self._data.get(section)
        entry = table.get(key) if isinstance(table, dict) else None
        if entry is None:
            raise ConfigError(f"{where} is missing")
        self._used.add((section, key))
        if not isinstance(entry, dict) or "value" not in entry:
            raise ConfigError(f'{where} must look like {{ value = 1.0, tag = "estimated" }}')
        number = entry["value"]
        if type(number) not in (int, float):
            raise ConfigError(f"{where} must be a number, not {number!r}")
        try:
            number = float(number)
        except OverflowError:
            number = inf
        if not isfinite(number):
            raise ConfigError(f"{where} must be a normal number, not {number}")
        if not low <= number <= high:
            raise ConfigError(f"{where} must be between {low} and {high}, not {number}")
        if entry.get("tag") not in TAGS:
            raise ConfigError(f"{where} needs a tag: {', '.join(TAGS)}")
        source = entry.get("source")
        known = isinstance(source, str) and source in self._sources
        if entry["tag"] == "published" and not known:
            raise ConfigError(f"{where} is published, so it needs a source listed in [sources]")
        unit = next(unit for unit in _UNITS if key.endswith(unit))
        return number * _UNITS[unit]

    def has(self, section: str, key: str) -> bool:
        table = self._data.get(section)
        return isinstance(table, dict) and key in table

    def check_nothing_unknown(self) -> None:
        for section, table in self._data.items():
            for key in table if isinstance(table, dict) else [""]:
                if (section, key) not in self._used:
                    name = f"{section}.{key}" if key else section
                    raise ConfigError(f"{self.path}: {name} is not a known setting")


def load_aircraft(folder: Path) -> AircraftData:
    file = _TaggedFile(folder / "aircraft.toml")
    value = file.value
    full = (folder / "aero").is_dir()  # NASA's full tables, or else the textbook's few
    if file.has("mass", "empty_lb"):
        mass_without_fuel_kg, fuel = load_weights(file, _load_inertia(file))
    else:
        mass_without_fuel_kg, fuel = _mass_without_fuel(file), None
    load_engine = load_propulsion if (folder / "propulsion").is_dir() else _load_engine
    data = AircraftData(
        folder=folder,
        mass_without_fuel_kg=mass_without_fuel_kg,
        fuel=fuel,
        inertia=_load_inertia(file),
        aero=load_tunnel_aero(file, folder) if full else _load_aero(file, folder),
        engine=load_engine(file, folder),
        tail=_load_actuator(file, "tail"),
        aileron=_load_actuator(file, "aileron"),
        rudder=_load_actuator(file, "rudder"),
        warnings=WarningLimits(
            stall_alpha_rad=value("warnings", "stall_alpha_deg", 5, 90),
            max_load_factor_g=value("warnings", "max_load_factor_g", 1, 20),
            min_load_factor_g=value("warnings", "min_load_factor_g", -20, 0),
            low_fuel_kg=value("warnings", "low_fuel_kg", 0, 20000),
            ground_height_m=value("warnings", "ground_height_m", 0, 5000),
            ground_time_s=value("warnings", "ground_time_s", 0, 60),
        ),
        **(_load_full_controls(file) if full else {}),
    )
    file.check_nothing_unknown()
    return data


def _mass_without_fuel(file: _TaggedFile) -> float:
    reference = file.value("mass", "reference_mass_slug", 10, 10000)
    fuel = file.value("mass", "reference_fuel_kg", 0, 50000)
    if fuel >= reference:
        raise ConfigError(f"{file.path}: mass.reference_fuel_kg must be less than the whole mass")
    return reference - fuel


def _load_inertia(file: _TaggedFile) -> Inertia:
    inertia = Inertia(
        *(file.value("inertia", f"{axes}_slugft2", 1, 1e7) for axes in ("xx", "yy", "zz")),
        file.value("inertia", "xz_slugft2", -1e7, 1e7),
    )
    if inertia.xz_kgm2**2 >= inertia.xx_kgm2 * inertia.zz_kgm2:
        raise ConfigError(f"{file.path}: inertia.xz_slugft2 is too large for a real object")
    return inertia


def _load_actuator(file: _TaggedFile, name: str) -> Actuator:
    return Actuator(
        limit_rad=file.value(name, "limit_deg", 0.1, 90),
        rate_limit_radps=file.value(name, "rate_limit_degps", 1, 1000),
        lag_s=file.value(name, "lag_s", 0.001, 2),
    )


def _load_full_controls(file: _TaggedFile) -> dict:
    """The controls that only the full tables describe."""
    value = file.value
    section = "leading_edge_flap"
    return {
        "leading_edge_flap": replace(
            _load_actuator(file, section),
            lower_limit_rad=value(section, "lower_limit_deg", -10, 0),
        ),
        "flap_schedule": FlapSchedule(
            per_alpha=value(section, "schedule_alpha_coefficient", 0, 10),
            per_pressure_rad=value(section, "schedule_pressure_deg", 0, 90),
            offset_rad=value(section, "schedule_offset_deg", -45, 45),
        ),
        "speed_brake": replace(_load_actuator(file, "speed_brake"), lower_limit_rad=0.0),
        "tail_per_aileron": value("aileron", "tail_share_fraction", 0, 1),
    }


def _load_engine(file: _TaggedFile, folder: Path) -> EngineData:
    tables = [
        load_csv(folder / f"thrust_{name}_lbf.csv") for name in ("idle", "dry", "afterburner")
    ]
    altitudes, machs = _shared_inputs(tables)
    to_newtons = _POUND_FORCE_N.__mul__
    dry = file.value("engine", "dry_fuel_lb_per_lbf_h", 0, 10)
    return EngineData(
        altitude_m=tables[0].axis(altitudes, _FOOT_M),
        mach=tables[0].axis(machs),
        idle_n=tables[0].convert(to_newtons),
        dry_n=tables[1].convert(to_newtons),
        afterburner_n=tables[2].convert(to_newtons),
        spin_momentum_kgm2ps=file.value("engine", "spin_momentum_slugft2ps", -10000, 10000),
        dry_fuel_kg_per_ns=dry,
        afterburner_fuel_kg_per_ns=file.value("engine", "afterburner_fuel_lb_per_lbf_h", 0, 10),
        idle_fuel_fraction=file.value("engine", "idle_fuel_fraction", 0, 1),
    )


def _load_aero(file: _TaggedFile, folder: Path) -> AeroData:
    """Load the tables, turning published deflection signs into contract signs.

    Published: positive tail, aileron and rudder angles give NEGATIVE pitch, roll and yaw
    moments. Contract: positive gives positive. So each deflection changes sign.
    """
    value = file.value
    by_tail = [load_csv(folder / f"{name}.csv") for name in ("cx", "cm")]
    by_beta_size = [load_csv(folder / f"{name}.csv") for name in ("cl", "cn")]
    by_beta = [
        load_csv(folder / f"{name}.csv")
        for name in ("cl_aileron", "cn_aileron", "cl_rudder", "cn_rudder")
    ]
    cz, damping = load_csv(folder / "cz.csv"), load_csv(folder / "damping.csv")

    alphas, tails = _shared_inputs(by_tail)
    _, beta_sizes = _shared_inputs(by_beta_size)
    _, betas = _shared_inputs(by_beta)
    for table in (*by_beta_size, *by_beta, cz, damping):
        if table.row_points != alphas:
            raise ConfigError(f"{table.path}: the alpha column differs from {by_tail[0].path.name}")
    if beta_sizes[0] != 0:
        raise ConfigError(f"{by_beta_size[0].path}: the first beta must be 0")
    if cz.column_names != ("cz",):
        raise ConfigError(f"{cz.path}: needs exactly one column, cz")
    if damping.column_names != DAMPING_COLUMNS:
        raise ConfigError(f"{damping.path}: the columns must be {', '.join(DAMPING_COLUMNS)}")

    # Changing the sign of the tail angle reverses the order of the columns.
    cx, cm = (tuple(row[::-1] for row in table.rows) for table in by_tail)

    # These four hold the moment caused by one full reference deflection.
    aileron = -1.0 / value("aerodynamics", "aileron_reference_deg", 1, 90)
    rudder = -1.0 / value("aerodynamics", "rudder_reference_deg", 1, 90)
    per_radian = [
        table.convert(scale.__mul__)
        for table, scale in zip(by_beta, (aileron, aileron, rudder, rudder), strict=True)
    ]

    chord_m = value("geometry", "mean_chord_ft", 0.1, 100)
    cg_ahead = value("geometry", "table_reference_chord_fraction", 0, 1) - value(
        "geometry", "centre_of_gravity_chord_fraction", 0, 1
    )
    degree = radians(1.0)
    return AeroData(
        alpha_rad=by_tail[0].axis(alphas, degree),
        tail_rad=by_tail[0].axis([-tail for tail in reversed(tails)], degree),
        beta_size_rad=by_beta_size[0].axis(beta_sizes, degree),
        beta_rad=by_beta[0].axis(betas, degree),
        cx=cx,
        cm=cm,
        cz=tuple(row[0] for row in cz.rows),
        cl=by_beta_size[0].rows,
        cn=by_beta_size[1].rows,
        cl_aileron=per_radian[0],
        cn_aileron=per_radian[1],
        cl_rudder=per_radian[2],
        cn_rudder=per_radian[3],
        damping=damping.rows,
        cz_per_tail_rad=-value("aerodynamics", "cz_per_tail_per_deg", -1, 1),
        cy_per_beta_rad=value("aerodynamics", "cy_per_beta_per_deg", -1, 1),
        cy_per_aileron_rad=-value("aerodynamics", "cy_per_aileron_per_deg", -1, 1),
        cy_per_rudder_rad=-value("aerodynamics", "cy_per_rudder_per_deg", -1, 1),
        wing_area_m2=value("geometry", "wing_area_ft2", 1, 10000),
        span_m=value("geometry", "wing_span_ft", 1, 300),
        chord_m=chord_m,
        cg_ahead_m=cg_ahead * chord_m,
        beyond=load_beyond(file),
    )


def _shared_inputs(tables: Sequence) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """The row and column inputs of tables that must all use the same ones."""
    first = tables[0]
    rows, columns = first.row_points, first.column_points()
    first.axis(columns)  # complains if they are out of order
    for table in tables[1:]:
        if table.row_points != rows or table.column_points() != columns:
            raise ConfigError(f"{table.path}: its inputs differ from those in {first.path.name}")
    return rows, columns
