"""Loads and checks the settings files."""

from f22sim.config.loader import (
    load_control_settings,
    load_graphics_settings,
    load_sim_settings,
)
from f22sim.contracts import ConfigError

__all__ = [
    "ConfigError",
    "load_control_settings",
    "load_graphics_settings",
    "load_sim_settings",
]
