from dataclasses import replace
from math import radians

import pytest
from direct.showbase.ShowBase import ShowBase
from panda3d.core import loadPrcFileData

from f22sim.contracts import (
    AircraftState,
    ControlOutputs,
    KeyState,
    PilotCommand,
    SimSnapshot,
    ViewFrame,
)
from f22sim.contracts.rotations import quaternion_from_euler


@pytest.fixture(scope="module")
def base():
    loadPrcFileData("tests", "win-size 320 180\naudio-library-name null")
    base = ShowBase(windowType="offscreen")
    yield base
    base.destroy()


@pytest.fixture
def make_frame():
    """Build a ViewFrame from the few values a test cares about. Angles in degrees."""

    def make(
        position=(0.0, 0.0, -500.0),
        roll=0.0,
        pitch=0.0,
        heading=0.0,
        time_s=0.0,
        press=(),
        controls=None,
        power=0.5,
        paused=False,
    ):
        state = AircraftState(
            position_ned_m=position,
            velocity_body_mps=(200.0, 0.0, 0.0),
            attitude=quaternion_from_euler(radians(roll), radians(pitch), radians(heading)),
            engine_power=(power, power),
        )
        state = replace(state, controls=controls or ControlOutputs())
        snapshot = SimSnapshot(
            time_s, 0, state, 200.0, 0.6, 20000.0, 0.0, 0.0, 1.0, -position[2], 0.0, -position[2]
        )
        keys = KeyState(pressed=frozenset(press))
        return ViewFrame(snapshot, PilotCommand(), keys, 1 / 60, paused)

    return make
