"""Keeps the instruments calm when the simulation sends something that is not a number."""

from dataclasses import replace
from math import isfinite

from f22sim.contracts import AircraftState, PilotCommand, SimSnapshot

_SNAPSHOT = (
    "time_s", "mach", "dynamic_pressure_pa", "alpha_rad", "altitude_m", "climb_rate_mps",
    "accelerometer_body_g",
)  # fmt: skip
_STATE = ("attitude", "rates_body_radps", "fuel_kg", "engine_power")
_COMMAND = ("pitch", "roll", "yaw", "throttle")


def _is_good(value) -> bool:
    return all(map(isfinite, value)) if isinstance(value, tuple) else isfinite(value)


class LastGood:
    """Replaces every bad value by the last good one of the same name."""

    def __init__(self) -> None:
        # Shown if the very first values are bad: level, on the ground, standing still.
        state = AircraftState((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        self._good = {name: 0.0 for name in _SNAPSHOT + _COMMAND}
        self._good["accelerometer_body_g"] = (0.0, 0.0, -1.0)
        self._good |= {name: getattr(state, name) for name in _STATE}

    def _repair(self, thing, names):
        bad = {}
        for name in names:
            value = getattr(thing, name)
            if _is_good(value):
                self._good[name] = value
            else:
                bad[name] = self._good[name]
        return replace(thing, **bad) if bad else thing

    def clean(self, snapshot: SimSnapshot, command: PilotCommand):
        state = self._repair(snapshot.state, _STATE)
        snapshot = self._repair(snapshot, _SNAPSHOT)
        if state is not snapshot.state:
            snapshot = replace(snapshot, state=state)
        return snapshot, self._repair(command, _COMMAND)
