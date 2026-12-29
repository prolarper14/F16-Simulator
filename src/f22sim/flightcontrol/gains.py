"""Loads config/flightcontrol/<aircraft>.toml, in which every value states its origin.

Numbers keep the units and signs of NASA's diagrams, so they can be compared directly:
degrees, degrees per second, g, and kilopascals. controller.py converts at its border.
"""

import tomllib
from dataclasses import dataclass, field, fields
from math import isfinite
from pathlib import Path

from f22sim.contracts import ConfigError
from f22sim.flightcontrol.filters import Schedule

TAGS = ("published", "estimated", "tuned")


def _number(low: float, high: float):
    return field(metadata={"low": low, "high": high})


def _graph(low: float, high: float):
    """A list of [input, output] points; the limits apply to the outputs."""
    return field(metadata={"low": low, "high": high, "graph": True})


@dataclass(frozen=True, slots=True)
class StickGains:
    """Commands against how far the stick is moved, from -1 to 1."""

    smoothing_per_s: float = _number(1, 1000)
    pitch_command_g: Schedule = _graph(-20, 20)
    roll_command_degps: Schedule = _graph(-720, 720)
    rudder_command_deg: Schedule = _graph(-90, 90)


@dataclass(frozen=True, slots=True)
class PitchGains:
    max_increment_g: float = _number(0.1, 20)
    min_increment_g_by_kpa: Schedule = _graph(-20, 0)
    command_smoothing_per_s: float = _number(0.1, 1000)
    alpha_min_deg: float = _number(-90, 0)
    alpha_max_deg: float = _number(1, 90)
    alpha_smoothing_per_s: float = _number(0.1, 1000)
    tail_per_alpha: float = _number(0, 10)
    alpha_limit_soft_deg: float = _number(0, 90)
    alpha_limit_soft_g_per_deg: float = _number(0, 20)
    alpha_limit_hard_deg: float = _number(0, 90)
    alpha_limit_hard_g_per_deg: float = _number(0, 20)
    alpha_limit_rate_lead: float = _number(0, 10)
    alpha_limit_rate_gain_by_kpa: Schedule = _graph(0, 10)
    washout_per_s: float = _number(0.01, 100)
    rate_g_per_degps: float = _number(0, 10)
    g_smoothing_per_s: float = _number(1, 1000)
    lead_ratio: float = _number(1, 20)
    lead_pole_per_s: float = _number(0.1, 1000)
    loop_deg_per_g: float = _number(0.01, 100)
    loop_gain_by_kpa: Schedule = _graph(0, 10)
    integral_per_s: float = _number(0, 100)
    integral_limit_deg: float = _number(0, 90)
    tail_limit_deg: float = _number(1, 90)
    windup_gain: float = _number(0, 100)
    steady_g_per_alpha: float = _number(0, 1)


@dataclass(frozen=True, slots=True)
class RollGains:
    command_smoothing_per_s: float = _number(0.1, 1000)
    command_easing: float = _number(0, 50)
    command_easing_per_s: float = _number(0.1, 1000)
    rate_smoothing_per_s: float = _number(1, 1000)
    notch_top_s2: float = _number(0, 20)
    notch_top_s1: float = _number(0, 10000)
    notch_bottom_s1: float = _number(1, 10000)
    notch_s0: float = _number(1, 1e6)
    aileron_per_degps: float = _number(0.001, 10)
    loop_gain_by_kpa: Schedule = _graph(0, 10)
    aileron_limit_deg: float = _number(1, 90)
    differential_tail_per_aileron: float = _number(0, 2)


@dataclass(frozen=True, slots=True)
class RollRateLimitGains:
    """Lowers the largest roll rate the pilot can ask for where fast rolls are dangerous."""

    low_pressure_kpa: float = _number(0, 200)
    degps_per_kpa: float = _number(0, 1000)
    alpha_deg: float = _number(0, 90)
    degps_per_alpha: float = _number(0, 100)
    tail_down_deg: float = _number(-90, 90)
    degps_per_tail: float = _number(0, 100)
    max_reduction_degps: float = _number(0, 720)
    share_by_roll_degps: Schedule = _graph(0, 1)
    pseudo_alpha_per_degps: float = _number(0, 10)
    pseudo_alpha_smoothing_per_s: float = _number(0.01, 1000)
    pseudo_alpha_deg: Schedule = _graph(0, 90)


@dataclass(frozen=True, slots=True)
class YawGains:
    pedal_share_by_alpha_deg: Schedule = _graph(0, 1)
    pedal_share_by_roll_degps: Schedule = _graph(0, 1)
    rate_smoothing_per_s: float = _number(1, 1000)
    lead_ratio: float = _number(1, 20)
    lead_pole_per_s: float = _number(0.1, 1000)
    washout_gain: float = _number(0, 20)
    washout_per_s: float = _number(0.01, 100)
    side_g_gain: float = _number(0, 200)
    loop_gain: float = _number(0, 10)
    loop_gain_by_kpa: Schedule = _graph(0, 10)
    interconnect_per_alpha: float = _number(0, 1)
    interconnect_offset_by_alpha_deg: Schedule = _graph(0, 5)
    interconnect_offset_by_pressure_ratio: Schedule = _graph(0, 5)
    rudder_limit_deg: float = _number(1, 90)


@dataclass(frozen=True, slots=True)
class SpinPreventionGains:
    alpha_deg: float = _number(1, 90)
    roll_degps_per_yaw_degps: float = _number(0, 100)
    rudder_per_yaw_degps: float = _number(0, 20)


@dataclass(frozen=True, slots=True)
class LeadingEdgeFlapGains:
    per_alpha: float = _number(0, 10)
    lead_ratio: float = _number(1, 20)
    lead_pole_per_s: float = _number(0.1, 1000)
    per_pressure_ratio: float = _number(-100, 100)
    offset_deg: float = _number(-90, 90)
    min_deg: float = _number(-90, 90)
    max_deg: float = _number(0, 90)


@dataclass(frozen=True, slots=True)
class SpeedBrakeGains:
    open_deg: float = _number(0, 90)


@dataclass(frozen=True, slots=True)
class PitchOverrideGains:
    alpha_deg: float = _number(0, 180)
    tail_deg: float = _number(0, 90)
    fade_s: float = _number(0.01, 10)


@dataclass(frozen=True, slots=True)
class Gains:
    stick: StickGains
    pitch: PitchGains
    roll: RollGains
    roll_rate_limit: RollRateLimitGains
    yaw: YawGains
    spin_prevention: SpinPreventionGains
    leading_edge_flap: LeadingEdgeFlapGains
    speed_brake: SpeedBrakeGains
    pitch_override: PitchOverrideGains


def load_gains(path: Path) -> Gains:
    try:
        with path.open("rb") as file:
            data = tomllib.load(file)
    except OSError as error:
        raise ConfigError(f"{path}: cannot read this file ({error.strerror})") from error
    except ValueError as error:  # bad TOML, not text, or an absurdly long number
        raise ConfigError(f"{path}: not valid TOML: {error}") from error

    sources = data.pop("sources", {})
    if not isinstance(sources, dict):
        raise ConfigError(f"{path}: sources must be a section, written [sources]")
    _reject_unknown(path, "", data, {f.name for f in fields(Gains)})
    sections = {}
    for section in fields(Gains):
        table = data.get(section.name)
        if not isinstance(table, dict):
            raise ConfigError(f"{path}: the section [{section.name}] is missing")
        known = fields(section.type)
        _reject_unknown(path, f"{section.name}.", table, {f.name for f in known})
        values = {}
        for setting in known:
            where = f"{path}: {section.name}.{setting.name}"
            values[setting.name] = _read(where, table.get(setting.name), setting.metadata, sources)
        sections[section.name] = section.type(**values)

    pitch, flap = sections["pitch"], sections["leading_edge_flap"]
    if pitch.alpha_limit_soft_deg > pitch.alpha_limit_hard_deg:
        raise ConfigError(f"{path}: pitch.alpha_limit_soft_deg must not exceed the hard limit")
    if flap.min_deg > flap.max_deg:
        raise ConfigError(f"{path}: leading_edge_flap.min_deg must not exceed max_deg")
    return Gains(**sections)


def _reject_unknown(path: Path, prefix: str, table: dict, known: set[str]) -> None:
    for name in table:
        if name not in known:
            raise ConfigError(f"{path}: {prefix}{name} is not a known setting")


def _read(where: str, entry: object, limits, sources: dict) -> float | Schedule:
    if entry is None:
        raise ConfigError(f"{where} is missing")
    if not isinstance(entry, dict) or "value" not in entry:
        raise ConfigError(f'{where} must look like {{ value = 1.0, tag = "tuned" }}')
    if unknown := entry.keys() - {"value", "tag", "source"}:
        raise ConfigError(f"{where} has an unknown part: {min(unknown)}")
    tag, source = entry.get("tag"), entry.get("source")
    if tag not in TAGS:
        raise ConfigError(f"{where} needs a tag: {', '.join(TAGS)}")
    # A source is a name from [sources], optionally followed by where to look in it.
    known = isinstance(source, str) and source.split(",")[0] in sources
    if (tag == "published" or source is not None) and not known:
        raise ConfigError(f"{where} needs a source listed in [sources]")

    low, high = limits["low"], limits["high"]
    if "graph" not in limits:
        return _check(where, entry["value"], low, high)
    points = entry["value"]
    if not isinstance(points, list) or not points:
        raise ConfigError(f"{where} must be a list of points, like [[0, 1], [10, 2]]")
    checked = []
    for point in points:
        if not isinstance(point, list) or len(point) != 2:
            raise ConfigError(f"{where}: each point must be a pair, like [10, 2], not {point!r}")
        x = _check(where, point[0], -1e6, 1e6)
        if checked and x <= checked[-1][0]:
            raise ConfigError(f"{where}: the first numbers of the points must increase")
        checked.append((x, _check(where, point[1], low, high)))
    return Schedule(tuple(checked))


def _check(where: str, number: object, low: float, high: float) -> float:
    if type(number) not in (int, float):
        raise ConfigError(f"{where} must be a number, not {number!r}")
    if not low <= number <= high or not isfinite(number):  # also refuses "not a number"
        raise ConfigError(f"{where} must be between {low} and {high}, not {number}")
    return float(number)
