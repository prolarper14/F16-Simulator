"""Shared data types. The only project package that other modules may import.

Only the orchestrator changes this package.
"""

from f22sim.contracts.blending import blend_snapshots
from f22sim.contracts.errors import ConfigError
from f22sim.contracts.interfaces import FlightController, FlightModel, InputSystem, View
from f22sim.contracts.settings import (
    ControlSettings,
    GraphicsSettings,
    JoystickSettings,
    KeyboardSettings,
    KeySettings,
    SimSettings,
    SimulationSettings,
    StartSettings,
    ViewSettings,
    WindowSettings,
)
from f22sim.contracts.types import (
    STICK_FLAG_COMPASS,
    STICK_FLAG_IMU,
    AircraftState,
    ControlOutputs,
    FlightWarning,
    HudGlass,
    InputSource,
    KeyState,
    PilotCommand,
    Quaternion,
    SimSnapshot,
    StickSample,
    StickStatus,
    Vector3,
    ViewFrame,
)

__all__ = [
    "STICK_FLAG_COMPASS",
    "STICK_FLAG_IMU",
    "AircraftState",
    "ConfigError",
    "ControlOutputs",
    "ControlSettings",
    "FlightController",
    "FlightModel",
    "FlightWarning",
    "GraphicsSettings",
    "HudGlass",
    "InputSource",
    "InputSystem",
    "JoystickSettings",
    "KeySettings",
    "KeyState",
    "KeyboardSettings",
    "PilotCommand",
    "Quaternion",
    "SimSettings",
    "SimSnapshot",
    "SimulationSettings",
    "StartSettings",
    "StickSample",
    "StickStatus",
    "Vector3",
    "View",
    "ViewFrame",
    "ViewSettings",
    "WindowSettings",
    "blend_snapshots",
]
