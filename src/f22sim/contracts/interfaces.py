"""What each module must provide. `app` uses the modules only through these."""

from typing import Protocol

from f22sim.contracts.types import (
    AircraftState,
    ControlOutputs,
    KeyState,
    PilotCommand,
    SimSnapshot,
    ViewFrame,
)


class InputSystem(Protocol):
    def update(self, keys: KeyState, now_s: float, dt_s: float) -> PilotCommand:
        """Called once per drawn frame. dt_s is 0 while paused. Must never block."""
        ...

    def reset(self, throttle: float) -> None:
        """The flight restarts: set this throttle and switch the afterburner off."""
        ...

    def close(self) -> None: ...


class FlightController(Protocol):
    def update(self, command: PilotCommand, snapshot: SimSnapshot, dt_s: float) -> ControlOutputs:
        """Called once per physics step, before FlightModel.step."""
        ...

    def reset(self) -> None: ...


class FlightModel(Protocol):
    def trim(self, wanted: AircraftState) -> AircraftState:
        """Return a state that holds steady level flight.

        Keep the position, airspeed, heading and fuel of `wanted`. Choose the
        pitch attitude, body velocity, engine power and controls, including the
        throttle. Raise ConfigError if the aircraft cannot fly steadily there.
        Does not change the running simulation.
        """
        ...

    def reset(self, initial: AircraftState) -> SimSnapshot:
        """Start again from exactly `initial`, at time 0 and step 0."""
        ...

    def step(self, controls: ControlOutputs, dt_s: float) -> SimSnapshot: ...


class View(Protocol):
    """Implemented by both render and ui."""

    def update(self, frame: ViewFrame) -> None: ...
