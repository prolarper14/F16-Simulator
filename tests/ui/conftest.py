from math import cos, radians, sin

import numpy as np
import pytest
from direct.showbase.ShowBase import ShowBase
from panda3d.core import loadPrcFileData

from f22sim.contracts import (
    AircraftState,
    HudGlass,
    KeyState,
    PilotCommand,
    SimSnapshot,
    ViewFrame,
    ViewSettings,
)
from f22sim.contracts.rotations import quaternion_from_euler
from f22sim.render.f16_cockpit.layout import HUD_VISIBLE_CORNERS_M, LOOK_AHEAD_DEG
from f22sim.render.world import WorldView
from f22sim.ui import create_ui, symbols

GLASS = HudGlass(*HUD_VISIBLE_CORNERS_M)


def _make_frame(roll=0.0, pitch=0.0, heading=0.0, alpha=3.0, beta=0.0, speed=200.0, altitude=4000.0,
               time_s=60.0, g=1.0, press=(), warnings=(), paused=False, crashed=False,
               command=None):  # fmt: skip
    """Angles in degrees. The velocity follows from alpha and beta, as in the textbooks."""
    a, b = radians(alpha), radians(beta)
    velocity = (speed * cos(a) * cos(b), speed * sin(b), speed * sin(a) * cos(b))
    attitude = quaternion_from_euler(radians(roll), radians(pitch), radians(heading))
    state = AircraftState((0.0, 0.0, -altitude), velocity, attitude, fuel_kg=2000.0)
    snapshot = SimSnapshot(
        time_s, 0, state, speed, speed / 340.0, 0.6125 * speed**2, a, b, g, altitude, 0.0, altitude,
        crashed=crashed, warnings=frozenset(warnings),
    )  # fmt: skip
    keys = KeyState(pressed=frozenset(press))
    return ViewFrame(snapshot, command or PilotCommand(throttle=0.5), keys, 1 / 60, paused)


class Cockpit:
    """The real world view, cockpit and camera, with the HUD attached as `app` does it."""

    def __init__(self, base) -> None:
        self.base = base
        self.glass = GLASS
        self.world = WorldView(base, ViewSettings("low", radians(70.0), 40000.0), "f16")
        self.ui = create_ui(base, GLASS)
        self.world.f16.attach_hud(self.ui.hud)
        self.show(_make_frame(press=["camera"]))

    def show(self, frame) -> None:
        self.world.update(frame)
        self.ui.update(frame)

    def look_at(self, right_and_up_deg) -> None:
        self.world.f16.head.look_at(right_and_up_deg)

    def seen(self, name):
        """A part of the HUD as it hangs in the drawn world, below the cockpit."""
        return self.ui.hud.find(f"**/light/symbols/{name}")

    def picture(self):
        """Red, green and blue of every pixel, top row first."""
        self.base.graphicsEngine.renderFrame()
        self.base.graphicsEngine.renderFrame()
        image = self.base.win.getScreenshot()
        data = np.frombuffer(image.getRamImageAs("RGB").getData(), dtype=np.uint8)
        shape = (image.getYSize(), image.getXSize(), 3)
        return data.reshape(shape)[::-1].astype(float)


@pytest.fixture(scope="module")
def base():
    loadPrcFileData("tests", "win-size 1280 720\naudio-library-name null")
    base = ShowBase(windowType="offscreen")
    yield base
    base.destroy()


@pytest.fixture(scope="module")
def shared_cockpit(base):
    return Cockpit(base)


@pytest.fixture
def cockpit(shared_cockpit):
    """In the cockpit, with the pilot looking ahead."""
    shared_cockpit.look_at(LOOK_AHEAD_DEG)
    return shared_cockpit


@pytest.fixture(scope="session")
def make_frame():
    return _make_frame


@pytest.fixture
def panel_texts(monkeypatch):
    """Every text written on the glass from now on: (text, x, y, its lines)."""
    written = []
    draw = symbols.text_lines

    def spy(text, x, y, align=0.0):
        lines = draw(text, x, y, align)
        written.append((text, x, y, lines))
        return lines

    monkeypatch.setattr(symbols, "text_lines", spy)
    return written
