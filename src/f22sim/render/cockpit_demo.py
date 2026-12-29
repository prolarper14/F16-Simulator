"""Look around the F-16A cockpit in flight: uv run python -m f22sim.render.cockpit_demo

Hold A, D, S or W to glance left, right, down or back, as in the simulator. Hold the left
mouse button and move the mouse to look anywhere; 1 looks ahead again.
V changes the camera, P pauses, Esc quits.
"""

import argparse
import sys
import time
from dataclasses import replace
from math import radians

from direct.gui.OnscreenText import OnscreenText
from direct.showbase.ShowBase import ShowBase
from panda3d.core import TextNode, loadPrcFileData

from f22sim.contracts import (
    FlightWarning,
    KeyState,
    PilotCommand,
    SimSnapshot,
    ViewFrame,
    ViewSettings,
)
from f22sim.render.f16_cockpit import layout
from f22sim.render.quality import QUALITIES
from f22sim.render.scripted_flight import ScriptedFlight
from f22sim.render.world import WorldView

_GLANCES = {"a": "look_left", "d": "look_right", "s": "look_down", "w": "look_back"}
_LOOK_SPEED_DEG = 60.0  # when the mouse moves half the window's width


def pretend_flight(snapshot: SimSnapshot) -> tuple[SimSnapshot, PilotCommand]:
    """The scripted flight knows no angle of attack, fuel or stick: make some up."""
    p, q, _ = snapshot.state.rates_body_radps
    power = snapshot.state.engine_power[0]
    state = replace(snapshot.state, fuel_kg=max(2400.0 - 2.0 * snapshot.time_s, 0.0))
    warnings = frozenset({FlightWarning.OVER_G}) if snapshot.load_factor_g > 7.5 else frozenset()
    snapshot = replace(snapshot, state=state, alpha_rad=radians(2.0 * snapshot.load_factor_g),
                       warnings=warnings)  # fmt: skip
    command = PilotCommand(
        pitch=max(-1.0, min(1.0, 4.0 * q)), roll=max(-1.0, min(1.0, 0.6 * p)),
        throttle=min(power, 1.0), afterburner=power > 1.05,
    )  # fmt: skip
    return snapshot, command


def main() -> int:
    parser = argparse.ArgumentParser(description="Look around the F-16A cockpit")
    parser.add_argument("--quality", choices=QUALITIES, default="medium")
    parser.add_argument("--size", default="1280x720", help="window size, such as 1920x1080")
    parser.add_argument("--field-of-view", type=float, default=70.0, help="degrees")
    parser.add_argument("--start-at", type=float, default=0.0, metavar="SECONDS")
    parser.add_argument(
        "--benchmark",
        type=float,
        metavar="SECONDS",
        help="measure frame rate with vsync, then quit",
    )
    options = parser.parse_args()

    loadPrcFileData("demo", f"win-size {options.size.replace('x', ' ')}")
    loadPrcFileData("demo", "window-title F-16A cockpit\naudio-library-name null\nsync-video 1")
    if options.benchmark:
        loadPrcFileData("demo", "win-origin 0 0\nundecorated 1")
    base = ShowBase()
    base.disableMouse()
    base.setFrameRateMeter(not options.benchmark)
    settings = ViewSettings(options.quality, radians(options.field_of_view), 40000.0)
    view = WorldView(base, settings, "f16")
    cockpit = view.f16
    pressed = {"camera"}
    base.accept("v", pressed.add, ["camera"])
    base.accept("p", pressed.add, ["pause"])
    base.accept("escape", sys.exit)
    drag = {}

    def start_drag():
        if base.mouseWatcherNode.hasMouse():
            mouse = base.mouseWatcherNode.getMouse()
            drag["from"] = (mouse.x, mouse.y, *cockpit.head.look_deg)

    held = set()
    for key, action in _GLANCES.items():
        base.accept(key, held.add, [action])
        base.accept(f"{key}-up", held.discard, [action])
    base.accept("1", cockpit.head.look_at, [layout.LOOK_AHEAD_DEG])
    base.accept("mouse1", start_drag)
    base.accept("mouse1-up", drag.clear)
    if not options.benchmark:
        OnscreenText("Hold A D S W: glance   Hold left mouse: look around   1 ahead   "
                     "V camera   P pause   Esc quit",
                     parent=base.a2dTopLeft, pos=(0.05, -0.07), scale=0.045, fg=(1, 1, 1, 1),
                     shadow=(0, 0, 0, 0.6), align=TextNode.ALeft)  # fmt: skip

    flight = ScriptedFlight()
    snapshot = flight.advance(options.start_at)
    paused = False
    times, in_front, work_s = [], 0, 0.0
    started = previous = time.perf_counter()
    while True:
        now = time.perf_counter()
        dt, previous = now - previous, now
        times.append(dt)
        if options.benchmark and now - started > options.benchmark:
            break
        if "pause" in pressed:
            paused = not paused
        if not paused:
            snapshot = flight.advance(min(dt, 0.25))
        if drag and base.mouseWatcherNode.hasMouse():
            mouse = base.mouseWatcherNode.getMouse()
            x, y, right, up = drag["from"]
            up = max(-85.0, min(85.0, up + (mouse.y - y) * _LOOK_SPEED_DEG))
            cockpit.head.look_at((right + (mouse.x - x) * _LOOK_SPEED_DEG * 1.5, up))
        shown, command = pretend_flight(snapshot)
        frame = ViewFrame(shown, command, KeyState(frozenset(held), frozenset(pressed)), dt, paused)
        pressed.clear()
        before = time.perf_counter()
        cockpit.update(frame)
        work_s += time.perf_counter() - before
        view.update(frame)
        base.taskMgr.step()
        in_front += base.win.getProperties().getForeground()
    if options.benchmark:
        steady = sorted(times[60:])
        slow = steady[-max(1, len(steady) // 100) :]
        print(
            f"{base.win.getXSize()}x{base.win.getYSize()} {options.quality}: "
            f"average {len(steady) / sum(steady):.1f} fps, 1% low {len(slow) / sum(slow):.1f} fps, "
            f"moving the instruments {1000 * work_s / len(times):.3f} ms per frame, "
            f"in front {in_front / len(times):.0%}"
        )
    base.destroy()
    return 0


if __name__ == "__main__":
    sys.exit(main())
