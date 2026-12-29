"""Loads the full F-16 tables from the "aero" folder of an aircraft, in SI and contract signs.

Published: positive tail, aileron and rudder angles give NEGATIVE pitch, roll and yaw
moments. Contract: positive gives positive. So each deflection changes sign here.
"""

from collections.abc import Sequence
from dataclasses import dataclass
from math import radians, sin
from pathlib import Path

from f22sim.contracts import ConfigError
from f22sim.physics.aerodynamics import DAMPING_COLUMNS, BeyondTables, Rows
from f22sim.physics.tables import CsvTable, load_csv
from f22sim.physics.tunnel_aerodynamics import FACTORS, MachEffects, Stack, TunnelAeroData

_FOOT_M = 0.3048
_PSF_PA = 47.88025898  # one pound-force per square foot
_DEGREE = radians(1.0)
# The tail angles in the file names, in degrees with the published sign.
_PITCH_TAILS = {"25": "p25", "10": "p10", "0": "0", "-10": "m10", "-25": "m25"}
_SIDE_TAILS = {"25": "p25", "0": "0", "-25": "m25"}


type Grid = list[list[float]]  # alpha x beta


@dataclass(frozen=True, slots=True)
class _Folder:
    """The CSV files, which must agree on their angles of attack and sideslip."""

    path: Path
    alphas: tuple[float, ...]
    betas: tuple[float, ...]

    def grid(self, name: str, alphas: Sequence[float] | None = None) -> Grid:
        table = load_csv(self.path / f"{name}.csv")
        self._check_alpha(table, alphas)
        if table.column_points() != self.betas:
            raise ConfigError(f"{table.path}: the sideslip angles differ from those in cy.csv")
        return [list(row) for row in table.rows]

    def columns(
        self, name: str, names: Sequence[str], alphas: Sequence[float] | None = None
    ) -> CsvTable:
        table = load_csv(self.path / f"{name}.csv")
        self._check_alpha(table, alphas)
        if table.column_names != tuple(names):
            raise ConfigError(f"{table.path}: the columns must be {', '.join(names)}")
        return table

    def _check_alpha(self, table: CsvTable, alphas: Sequence[float] | None) -> None:
        if table.row_points != tuple(self.alphas if alphas is None else alphas):
            raise ConfigError(f"{table.path}: the alpha column differs from the other files")


def load_tunnel_aero(file, aircraft_folder: Path) -> TunnelAeroData:
    """`file` is the aircraft.toml of aircraft_data.py."""
    value = file.value
    path = aircraft_folder / "aero"
    first = load_csv(path / "cy.csv")
    flap_first = load_csv(path / "cy_flap_up.csv")
    folder = _Folder(path, first.row_points, first.column_points())
    alphas, flap_alphas = folder.alphas, flap_first.row_points
    if alphas[: len(flap_alphas)] != flap_alphas:
        raise ConfigError(f"{flap_first.path}: the alpha column differs from that in cy.csv")
    if 0.0 not in folder.betas:
        raise ConfigError(f"{first.path}: needs a column for sideslip 0")

    names = ("cx", "cy", "cz", "cl", "cm", "cn")
    down = {name: folder.grid(name if name == "cy" else f"{name}_tail_0") for name in names}
    up = {name: folder.grid(f"{name}_flap_up", flap_alphas) for name in names}

    # Changes caused by one control, first with the flap down and then the extra with it up.
    full = {
        "aileron": -value("aerodynamics", "aileron_reference_deg", 1, 90),
        "rudder": -value("aerodynamics", "rudder_reference_deg", 1, 90),
    }
    per_radian = [
        _scaled(_minus(folder.grid(f"{name}_{control}"), down[name]), 1.0 / full[control])
        for control in ("aileron", "rudder")
        for name in ("cy", "cl", "cn")
    ]
    extra_up = [
        _minus(
            _scaled(
                _minus(folder.grid(f"{name}_aileron_flap_up", flap_alphas), up[name]),
                1.0 / full["aileron"],
            ),
            change,
        )
        for name, change in zip(("cy", "cl", "cn"), per_radian[:3], strict=True)
    ]

    # Changing the sign of the tail angle: +25 in the file is -25 here, so the order holds.
    pitch = [
        [_minus(folder.grid(f"{name}_tail_{tail}"), down[name]) for name in ("cx", "cz", "cm")]
        for tail in _PITCH_TAILS.values()
    ]
    side_tables = {
        tail: [folder.grid(f"{name}_tail_{tail}") for name in ("cl", "cn")]
        for tail in _SIDE_TAILS.values()
    }

    side = [
        [_minus(grid, down[name]) for name, grid in zip(("cl", "cn"), grids, strict=True)]
        for grids in side_tables.values()
    ]

    chord_m = value("geometry", "mean_chord_ft", 0.1, 100)
    cg_ahead = value("geometry", "table_reference_chord_fraction", 0, 1) - value(
        "geometry", "centre_of_gravity_chord_fraction", 0, 1
    )
    factor = load_csv(path / "tail_moment_factor.csv")
    if factor.row_points != tuple(sorted(map(float, _PITCH_TAILS))) or len(factor.rows[0]) != 1:
        raise ConfigError(f"{factor.path}: needs one value for tail -25, -10, 0, 10 and 25")
    deep_stall = load_csv(path / "cm_deep_stall.csv")
    folder._check_alpha(deep_stall, None)
    deep_stall_tails = deep_stall.column_points()
    deep_stall.axis(deep_stall_tails)  # complains if they are out of order

    wing_area_ft2 = value("geometry", "wing_area_ft2", 1, 10000)
    brake_open_rad = value("aerodynamics", "speed_brake_reference_deg", 1, 90)
    brake_share = value("aerodynamics", "speed_brake_fraction", 0, 1)
    front_area_ft2 = value("aerodynamics", "speed_brake_area_ft2", 0, 1000) * sin(brake_open_rad)
    # Smaller than the real area, because the air at the plates is already slowed.
    front_area_ft2 *= value("aerodynamics", "speed_brake_slowed_air_fraction", 0, 1)
    plate = load_csv(path / "speed_brake_plate.csv")
    if plate.column_names != ("drag",):
        raise ConfigError(f"{plate.path}: the columns must be drag")

    return TunnelAeroData(
        alpha_rad=first.axis(alphas, _DEGREE),
        beta_rad=first.axis(folder.betas, _DEGREE),
        flap_alpha_rad=flap_first.axis(flap_alphas, _DEGREE),
        basic=_stack(*(down[name] for name in names), *per_radian),
        flap_up=_stack(*(_minus(up[name], down[name]) for name in names), *extra_up),
        pitch_tail_rad=first.axis([-float(tail) for tail in _PITCH_TAILS], _DEGREE),
        by_pitch_tail=tuple(_stack(*grids) for grids in pitch),
        side_tail_rad=first.axis([-float(tail) for tail in _SIDE_TAILS], _DEGREE),
        by_side_tail=tuple(_stack(*grids) for grids in side),
        tail_moment_factor=tuple(row[0] for row in reversed(factor.rows)),
        by_alpha=_load_by_alpha(
            folder, value("aerodynamics", "asymmetry_fraction", 0, 1), brake_share
        ),
        damping_flap_up=folder.columns("damping_flap_up", DAMPING_COLUMNS, flap_alphas).rows,
        deep_stall_tail_rad=deep_stall.axis([-t for t in reversed(deep_stall_tails)], _DEGREE),
        deep_stall_cm=tuple(row[::-1] for row in deep_stall.rows),
        flap_down_rad=value("aerodynamics", "flap_reference_deg", 1, 90),
        speed_brake_open_rad=brake_open_rad,
        speed_brake_mach=plate.axis(plate.row_points),
        speed_brake_drag=plate.convert((brake_share * front_area_ft2 / wing_area_ft2).__mul__),
        wing_area_m2=value("geometry", "wing_area_ft2", 1, 10000),
        span_m=value("geometry", "wing_span_ft", 1, 300),
        chord_m=chord_m,
        cg_ahead_m=cg_ahead * chord_m,
        beyond=load_beyond(file),
        mach_effects=_load_mach_effects(file, path),
    )


def load_beyond(file) -> BeyondTables:
    value = file.value
    return BeyondTables(
        blend_rad=value("beyond_tables", "blend_deg", 1, 45),
        broadside_cz=value("beyond_tables", "broadside_cz_coefficient", -5, 0),
        broadside_cm=value("beyond_tables", "broadside_cm_coefficient", -5, 0),
        tail_first_cx=value("beyond_tables", "tail_first_cx_coefficient", 0, 5),
        cn_per_beta_rad=value("beyond_tables", "cn_per_beta_per_deg", 0, 0.1),
        clp=value("beyond_tables", "clp_coefficient", -10, 0),
        cmq=value("beyond_tables", "cmq_coefficient", -100, 0),
        cnr=value("beyond_tables", "cnr_coefficient", -10, 0),
    )


def _load_by_alpha(folder: _Folder, asymmetry_share: float, brake_share: float) -> Rows:
    """Everything that depends on the angle of attack alone, side by side."""
    damping = folder.columns("damping", DAMPING_COLUMNS)
    recovery = folder.columns("recovery_setting", ("cx", "cz", "cm")).convert(
        (1.0 - brake_share).__mul__
    )
    brake_moment = folder.columns("speed_brake_moment", ("cm",)).convert(brake_share.__mul__)
    small = folder.columns("small_corrections", ("cm", "cn_per_beta_deg", "cl_per_beta_deg"))
    asymmetry = folder.columns("asymmetry", ("cy", "cl", "cn")).convert(asymmetry_share.__mul__)
    return tuple(
        (*damping_row, *recovery_row, cm, cn / _DEGREE, cl / _DEGREE, *moment_row, *push_row)
        for damping_row, recovery_row, (cm, cn, cl), moment_row, push_row in zip(
            damping.rows, recovery, small.rows, brake_moment, asymmetry, strict=True
        )
    )


def _load_mach_effects(file, path: Path) -> MachEffects:
    """Each correction is multiplied by its setting in aircraft.toml, so 0 switches it off."""

    def share(key: str) -> float:
        return file.value("mach_effects", f"{key}_fraction", 0, 1)

    cx, cz = load_csv(path / "mach_cx.csv"), load_csv(path / "mach_cz.csv")
    aileron, rudder = load_csv(path / "mach_aileron.csv"), load_csv(path / "mach_rudder.csv")
    factors = load_csv(path / "mach_factors.csv")
    for one, other in ((cx, cz), (aileron, rudder)):
        if (one.row_points, one.column_names) != (other.row_points, other.column_names):
            raise ConfigError(f"{other.path}: its inputs differ from those in {one.path.name}")
    if factors.column_names != FACTORS:
        raise ConfigError(f"{factors.path}: the columns must be {', '.join(FACTORS)}")
    slowest = cx.row_points[0]
    if factors.row_points[0] != slowest or aileron.row_points[0] != slowest:
        raise ConfigError(f"{path}: all mach_ files must start at the same Mach number")
    neutral = (0.0, *[1.0] * (len(FACTORS) - 1))
    for table, nothing in (
        (cx, [0.0] * len(cx.rows[0])),
        (cz, [0.0] * len(cz.rows[0])),
        (factors, neutral),
        (aileron, [1.0] * len(aileron.rows[0])),
        (rudder, [1.0] * len(rudder.rows[0])),
    ):
        if table.rows[0] != tuple(nothing):
            raise ConfigError(f"{table.path}: the first Mach number must change nothing")

    controls, sideslip, damping = share("controls"), share("sideslip"), share("damping")
    shares = (share("lift_centre"), controls, *[sideslip] * 3, *[damping] * 3)

    def weaken(factor: float) -> float:
        return 1.0 + (factor - 1.0) * controls

    return MachEffects(
        mach=cx.axis(cx.row_points),
        alpha_rad=cx.axis(cx.column_points(), _DEGREE),
        cx=cx.convert(share("drag").__mul__),
        cz=cz.convert(share("lift").__mul__),
        factor_mach=factors.axis(factors.row_points),
        factors=tuple(
            tuple(n + (x - n) * s for n, x, s in zip(neutral, row, shares, strict=True))
            for row in factors.rows
        ),
        control_mach=aileron.axis(aileron.row_points),
        pressure_pa=aileron.axis(aileron.column_points(), _PSF_PA),
        aileron=aileron.convert(weaken),
        rudder=rudder.convert(weaken),
    )


def _minus(grid: Grid, other: Grid) -> Grid:
    """The difference; if `other` has more angles of attack, they are left out."""
    return [
        [a - b for a, b in zip(row, row2, strict=True)]
        for row, row2 in zip(grid, other, strict=False)
    ]


def _scaled(grid: Grid, factor: float) -> Grid:
    return [[value * factor for value in row] for row in grid]


def _stack(*grids: Grid) -> Stack:
    return tuple(tuple(zip(*rows, strict=True)) for rows in zip(*grids, strict=True))
