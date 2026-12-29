"""Read TOML files into the settings dataclasses, checking every value."""

import tomllib
from dataclasses import fields, is_dataclass
from math import isfinite, radians
from pathlib import Path
from typing import get_type_hints

from f22sim.contracts import ConfigError, ControlSettings, GraphicsSettings, SimSettings


def load_sim_settings(config_dir: Path) -> SimSettings:
    return _load(config_dir / "sim.toml", SimSettings)


def load_control_settings(config_dir: Path) -> ControlSettings:
    path = config_dir / "controls.toml"
    settings = _load(path, ControlSettings)
    if settings.joystick.dead_zone_rad >= settings.joystick.max_tilt_rad:
        raise ConfigError(f"{path}: joystick.dead_zone_deg must be less than max_tilt_deg")
    _check_keys_differ(path, settings)
    return settings


def load_graphics_settings(config_dir: Path) -> GraphicsSettings:
    return _load(config_dir / "graphics.toml", GraphicsSettings)


def _check_keys_differ(path: Path, settings: ControlSettings) -> None:
    action_for_key: dict[str, str] = {}
    for item in fields(settings.keys):
        key = getattr(settings.keys, item.name)
        if key in action_for_key:
            raise ConfigError(
                f"{path}: keys.{item.name} and keys.{action_for_key[key]} both use '{key}'"
            )
        action_for_key[key] = item.name


def _load[T](path: Path, settings_type: type[T]) -> T:
    try:
        with path.open("rb") as file:
            data = tomllib.load(file)
    except OSError as error:
        raise ConfigError(f"{path}: cannot read this file ({error.strerror})") from error
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as error:
        raise ConfigError(f"{path}: not valid TOML: {error}") from error
    return _build(path, settings_type, data, "")


def _build(path: Path, settings_type, data: dict, prefix: str):
    """Fill one dataclass from one TOML table. Tables inside it are filled the same way."""
    types = get_type_hints(settings_type)
    remaining = dict(data)
    values = {}
    for item in fields(settings_type):
        in_degrees = item.name.endswith("_rad")
        key = item.name.removesuffix("_rad") + "_deg" if in_degrees else item.name
        where = f"{path}: {prefix}{key}"
        if key not in remaining:
            raise ConfigError(f"{where} is missing")
        raw = remaining.pop(key)
        if is_dataclass(types[item.name]):
            if not isinstance(raw, dict):
                raise ConfigError(f"{where} must be a section, written [{prefix}{key}]")
            values[item.name] = _build(path, types[item.name], raw, f"{prefix}{key}.")
        else:
            value = _check(where, raw, types[item.name], item.metadata)
            values[item.name] = radians(value) if in_degrees else value
    if remaining:
        raise ConfigError(f"{path}: {prefix}{next(iter(remaining))} is not a known setting")
    return settings_type(**values)


def _check(where: str, value, expected: type, limits):
    if expected is float and type(value) is int:
        value = float(value)
    # `type() is` rather than isinstance, because Python counts true and false as integers.
    if type(value) is not expected:
        names = {bool: "true or false", int: "a whole number", float: "a number", str: "text"}
        raise ConfigError(f"{where} must be {names[expected]}, not {value!r}")
    if expected is float and not isfinite(value):
        raise ConfigError(f"{where} must be a normal number, not {value!r}")
    if expected is str and not value.strip():
        raise ConfigError(f"{where} must not be empty")
    if "low" in limits and not limits["low"] <= value <= limits["high"]:
        raise ConfigError(
            f"{where} must be between {limits['low']} and {limits['high']}, not {value}"
        )
    if "choices" in limits and value not in limits["choices"]:
        raise ConfigError(f"{where} must be one of {', '.join(limits['choices'])}, not '{value}'")
    return value
