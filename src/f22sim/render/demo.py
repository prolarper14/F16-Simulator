"""Watch the scripted flight: uv run python -m f22sim.render.demo

Esc quits, V changes the camera, P pauses. Add --help to see the options.
"""

import argparse
import sys
import time
from math import radians

from direct.gui.OnscreenText import OnscreenText
from direct.showbase.ShowBase import ShowBase
from panda3d.core import TextNode, loadPrcFileData

from f22sim.contracts import KeyState, PilotCommand, ViewFrame, ViewSettings
from f22sim.render import create_world_view
from f22sim.render.quality import QUALITIES
from f22sim.render.scripted_flight import ScriptedFlight


def main() -> int:
    parser = argparse.ArgumentParser(description="Watch a scripted flight, without physics")
    parser.add_argument("--aircraft", choices=("f16", "f22_inspired"), default="f16")
    parser.add_argument("--quality", choices=QUALITIES, default="medium")
    parser.add_argument("--size", default="1280x720", help="window size, such as 1920x1080")
    parser.add_argument("--field-of-view", type=float, default=70.0, help="degrees")
    parser.add_argument("--view-distance", type=float, default=40000.0, help="metres")
    parser.add_argument(
        "--benchmark", type=float, metavar="SECONDS",
        help="measure the frame rate, then quit. Trust the result with --vsync: it is what you "
        "will see. Without it, the number shows only which scenes and settings are heavier. It "
        "is not a clean measure of spare capacity",
    )  # fmt: skip
    parser.add_argument(
        "--vsync", action="store_true", help="benchmark at the screen's own rate (recommended)"
    )
    parser.add_argument("--start-at", type=float, default=0.0, metavar="SECONDS")
    parser.add_argument("--cockpit", action="store_true", help="start in the cockpit")
    options = parser.parse_args()

    benchmark = options.benchmark is not None
    loadPrcFileData("demo", f"win-size {options.size.replace('x', ' ')}")
    loadPrcFileData("demo", "window-title Scripted flight")
    loadPrcFileData("demo", "audio-library-name null")
    loadPrcFileData("demo", f"sync-video {int(options.vsync or not benchmark)}")
    if benchmark:
        # The driver skips the pixels of a covered window, which gives absurdly high
        # numbers. Keep the window in front, and check below that it stayed there.
        loadPrcFileData("demo", "win-origin 0 0\nundecorated 1")
    base = ShowBase()
    base.disableMouse()
    base.setFrameRateMeter(not benchmark)

    settings = ViewSettings(options.quality, radians(options.field_of_view), options.view_distance)
    view = create_world_view(base, settings, options.aircraft)
    pressed = {"camera"} if options.cockpit else set()
    base.accept("v", pressed.add, ["camera"])
    base.accept("p", pressed.add, ["pause"])
    base.accept("escape", sys.exit, ["Stopped with Esc" if benchmark else 0])
    caption = OnscreenText(
        parent=base.a2dBottomLeft, pos=(0.05, 0.05), scale=0.05, fg=(1, 1, 1, 1),
        shadow=(0, 0, 0, 0.6), align=TextNode.ALeft, mayChange=True,
    )  # fmt: skip

    flight = ScriptedFlight()
    snapshot = flight.advance(options.start_at)
    paused = False
    # With vsync, simply time each frame. Without it, Python can hand over frames far
    # faster than the graphics card draws them. So every few frames, read back one spot of
    # the picture: that waits until all earlier drawing is really finished.
    group = 1 if options.vsync else 5
    corner = base.win.makeDisplayRegion(0, 0.01, 0, 0.01) if benchmark else None
    group_times: list[float] = []
    frames = 0
    frames_in_front = 0
    started = previous = group_started = time.perf_counter()
    while True:
        now = time.perf_counter()
        dt, previous = now - previous, now
        if "pause" in pressed:
            paused = not paused
        if not paused:
            snapshot = flight.advance(min(dt, 0.25))
        keys = KeyState(pressed=frozenset(pressed))
        pressed.clear()
        view.update(ViewFrame(snapshot, PilotCommand(), keys, dt, paused))
        height = snapshot.altitude_m
        caption.setText(f"{flight.leg_name}   {height:.0f} m   V camera   P pause   Esc quit")
        base.taskMgr.step()
        frames_in_front += base.win.getProperties().getForeground()
        frames += 1
        if benchmark and frames % group == 0:
            if not options.vsync:
                corner.getScreenshot()
            group_times.append(time.perf_counter() - group_started)
            group_started = time.perf_counter()
        if benchmark and now - started >= options.benchmark:
            break
    size = f"{base.win.getXSize()}x{base.win.getYSize()}"
    base.destroy()
    name = f"{options.quality} {size} vsync {'on' if options.vsync else 'off'}"
    _report(name, group, group_times, frames_in_front / frames)
    return 0


def _report(name: str, group: int, group_times: list[float], in_front: float) -> None:
    times = sorted(group_times[60 // group :])  # the first frames include starting up
    if not times:
        print(f"{name}: too few frames to measure")
        return
    slowest = times[-max(1, len(times) // 100) :]
    average = group * len(times) / sum(times)
    low = group * len(slowest) / sum(slowest)
    print(
        f"{name}: average {average:.0f} fps, 1% low {low:.0f} fps, "
        f"{len(times) * group} frames in groups of {group}"
    )
    if in_front < 0.99:
        print(f"NOT RELIABLE: the window was in front for only {in_front:.0%} of the time")


if __name__ == "__main__":
    sys.exit(main())
