"""Connects input, flight control and physics. Has no window, so tests can fly it.

Until landing gear and crash rules exist (M6), touching the ground ends the flight: time
stops until the pilot resets.
"""

from dataclasses import replace

from f22sim.app.clock import FixedStepClock
from f22sim.contracts import (
    AircraftState,
    FlightController,
    FlightModel,
    InputSystem,
    KeyState,
    SimSettings,
    SimSnapshot,
    StartSettings,
    ViewFrame,
    blend_snapshots,
)
from f22sim.contracts.rotations import quaternion_from_euler

_NOSE_M = 8.0  # estimated: how far the nose is ahead of the centre of gravity


def touches_ground(snapshot: SimSnapshot) -> bool:
    """In a dive the nose arrives first. This also keeps the pilot's eye above the ground."""
    w, x, y, z = snapshot.state.attitude
    nose_down_m = _NOSE_M * 2.0 * (x * z - w * y)  # down part of the direction the nose points
    return snapshot.height_above_ground_m <= max(0.0, nose_down_m)


def starting_state(start: StartSettings) -> AircraftState:
    return AircraftState(
        position_ned_m=(0.0, 0.0, -start.altitude_m),
        velocity_body_mps=(start.airspeed_mps, 0.0, 0.0),
        attitude=quaternion_from_euler(0.0, 0.0, start.heading_rad),
        fuel_kg=start.fuel_kg,
    )


class Simulation:
    def __init__(
        self,
        settings: SimSettings,
        pilot_input: InputSystem,
        controller: FlightController,
        model: FlightModel,
    ) -> None:
        self._input = pilot_input
        self._controller = controller
        self._model = model
        self._initial = model.trim(starting_state(settings.start))
        self._clock = FixedStepClock(
            settings.simulation.step_hz, settings.simulation.max_frame_time_s
        )
        self.paused = False
        self.reset()

    def reset(self) -> None:
        self._clock.reset()
        self._input.reset(max(self._initial.controls.throttle))
        self._controller.reset()
        self._newer = self._model.reset(self._initial)
        self._older = self._newer

    def advance(self, keys: KeyState, now_s: float, frame_dt_s: float) -> ViewFrame:
        """Run all physics steps due in this frame and return what to draw."""
        if "reset" in keys.pressed:
            self.reset()
        if "pause" in keys.pressed and not self._newer.crashed:
            self.paused = not self.paused

        simulated_dt_s = 0.0 if self.paused or self._newer.crashed else frame_dt_s
        command = self._input.update(keys, now_s, simulated_dt_s)
        for _ in range(self._clock.advance(simulated_dt_s)):
            controls = self._controller.update(command, self._newer, self._clock.step_s)
            self._older = self._newer
            self._newer = self._model.step(controls, self._clock.step_s)
            if touches_ground(self._newer):
                self._older = self._newer = replace(self._newer, crashed=True)
                break

        snapshot = blend_snapshots(self._older, self._newer, self._clock.fraction)
        return ViewFrame(snapshot, command, keys, frame_dt_s, self.paused)
