"""Starts the simulator: uv run f22sim"""

import argparse
import sys
import time
from pathlib import Path

from f22sim.app.keys import KeyTracker
from f22sim.app.simulation import Simulation
from f22sim.app.window import Window, check_key_names
from f22sim.config import (
    load_control_settings,
    load_graphics_settings,
    load_sim_settings,
)
from f22sim.contracts import ConfigError, HudGlass
from f22sim.flightcontrol import create_flight_controller
from f22sim.input import create_input
from f22sim.physics import create_flight_model
from f22sim.render import create_world_view
from f22sim.render.f16_cockpit.layout import HUD_VISIBLE_CORNERS_M
from f22sim.ui import create_ui

_DEFAULT_CONFIG_DIR = Path(__file__).resolve().parents[3] / "config"


def main(arguments: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="f22sim", description="F-22-inspired flight simulator")
    parser.add_argument(
        "--config", type=Path, default=_DEFAULT_CONFIG_DIR, help="folder with the settings files"
    )
    parser.add_argument("--frames", type=int, help="stop after this many frames (for testing)")
    parser.add_argument("--offscreen", action="store_true", help="no window (for testing)")
    options = parser.parse_args(arguments)

    try:
        run(options.config, options.frames, options.offscreen)
    except ConfigError as error:
        print(f"Settings problem: {error}", file=sys.stderr)
        return 2
    return 0


def run(config_dir: Path, max_frames: int | None, offscreen: bool) -> None:
    sim_settings = load_sim_settings(config_dir)
    control_settings = load_control_settings(config_dir)
    graphics_settings = load_graphics_settings(config_dir)
    aircraft = sim_settings.simulation.aircraft
    aircraft_dir = config_dir / "aircraft" / aircraft
    if not aircraft_dir.is_dir():
        raise ConfigError(
            f"{config_dir / 'sim.toml'}: simulation.aircraft is '{aircraft}', "
            f"but there is no folder {aircraft_dir}"
        )

    check_key_names(config_dir / "controls.toml", control_settings.keys)

    controller = create_flight_controller(config_dir / "flightcontrol" / f"{aircraft}.toml")
    model = create_flight_model(aircraft_dir)
    pilot_input = create_input(control_settings)
    window = None
    try:
        simulation = Simulation(sim_settings, pilot_input, controller, model)
        keyboard = KeyTracker(control_settings.keys)
        window = Window(graphics_settings.window, keyboard, offscreen)
        world = create_world_view(window, graphics_settings.view, aircraft)
        ui = create_ui(window, HudGlass(*HUD_VISIBLE_CORNERS_M) if world.f16 else None)
        if world.f16:
            world.f16.attach_hud(ui.hud)
        views = [world, ui]

        frames = 0
        previous_s = time.perf_counter()
        while not window.closing and (max_frames is None or frames < max_frames):
            now_s = time.perf_counter()
            keys = keyboard.sample()
            if "quit" in keys.pressed:
                break
            frame = simulation.advance(keys, now_s, now_s - previous_s)
            previous_s = now_s
            for view in views:
                view.update(frame)
            window.taskMgr.step()  # draws, and collects keyboard and window events
            frames += 1
    finally:
        pilot_input.close()
        if window is not None:
            window.destroy()


if __name__ == "__main__":
    sys.exit(main())
