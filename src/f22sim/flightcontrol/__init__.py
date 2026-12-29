"""Fly-by-wire. Owned by the Flight control role."""

from pathlib import Path

from f22sim.contracts import FlightController
from f22sim.flightcontrol.controller import F16FlightController
from f22sim.flightcontrol.gains import load_gains

__all__ = ["create_flight_controller"]


def create_flight_controller(gains_file: Path) -> FlightController:
    """gains_file is config/flightcontrol/<aircraft>.toml. Raises ConfigError if it is bad."""
    return F16FlightController(load_gains(gains_file))
