"""Flight physics. Owned by the Physics role. Never imports Panda3D."""

from pathlib import Path

from f22sim.contracts import FlightModel
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.flight_model import AircraftFlightModel

__all__ = ["create_flight_model"]


def create_flight_model(aircraft_dir: Path) -> FlightModel:
    """aircraft_dir is config/aircraft/<aircraft>. Raises ConfigError if a file is bad."""
    return AircraftFlightModel(load_aircraft(aircraft_dir))
