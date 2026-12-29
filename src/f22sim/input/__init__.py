"""Joystick and keyboard. Owned by the Joystick role."""

from functools import partial

from f22sim.contracts import ControlSettings, InputSystem
from f22sim.input.pilot import PilotInput
from f22sim.input.ports import open_joystick
from f22sim.input.reader import StickReader

__all__ = ["create_input"]


def create_input(settings: ControlSettings) -> InputSystem:
    """Start listening for the joystick straight away; it may be plugged in later."""
    joystick = settings.joystick
    if not joystick.enabled:
        return PilotInput(settings, None)
    reader = StickReader(partial(open_joystick, joystick.port, joystick.baud))
    reader.start()
    return PilotInput(settings, reader)
