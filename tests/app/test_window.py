from pathlib import Path
from types import SimpleNamespace

import pytest
from direct.showbase.MessengerGlobal import messenger
from direct.showbase.ShowBase import ShowBase

from f22sim.app import main
from f22sim.app.keys import KeyTracker
from f22sim.app.window import Window
from f22sim.config import load_control_settings, load_graphics_settings
from f22sim.contracts import PilotCommand

CONFIG = Path(__file__).parents[2] / "config"


@pytest.fixture
def window():
    keyboard = KeyTracker(load_control_settings(CONFIG).keys)
    window = Window(load_graphics_settings(CONFIG).window, keyboard, offscreen=True)
    window.keyboard = keyboard
    yield window
    window.destroy()


def test_keys_reach_the_tracker(window):
    messenger.send("shift")
    assert window.keyboard.sample().held == {"throttle_up"}
    messenger.send("shift-up")
    assert window.keyboard.sample().held == set()


def test_closing_the_window_asks_the_loop_to_stop(window):
    assert not window.closing
    window.userExit()
    assert window.closing


@pytest.mark.parametrize(("focused", "held"), [(True, {"throttle_up"}), (False, set())])
def test_keys_are_released_only_when_focus_is_lost(window, monkeypatch, focused, held):
    # An off-screen window has no focus, so stand in for a real one.
    properties = SimpleNamespace(getForeground=lambda: focused)
    fake = SimpleNamespace(getProperties=lambda: properties)
    monkeypatch.setattr(ShowBase, "windowEvent", lambda self, win: None)
    monkeypatch.setattr(window, "win", fake)
    messenger.send("shift")
    window.windowEvent(fake)
    assert window.keyboard.sample().held == held
    monkeypatch.undo()


class RecordingInput:
    closed = False

    def update(self, keys, now_s, dt_s):
        return PilotCommand()

    def reset(self, throttle):
        pass

    def close(self):
        self.closed = True


def test_the_joystick_is_released_even_after_a_crash(monkeypatch):
    pilot_input = RecordingInput()
    monkeypatch.setattr(main, "create_input", lambda settings: pilot_input)

    def broken(*arguments):
        raise RuntimeError("broken")

    monkeypatch.setattr(main, "create_ui", broken)
    with pytest.raises(RuntimeError, match="broken"):
        main.run(CONFIG, max_frames=1, offscreen=True)
    assert pilot_input.closed


def test_a_bad_aircraft_file_is_explained(monkeypatch, capsys):
    def broken(aircraft_dir):
        raise main.ConfigError("mass.toml: mass_kg is missing")

    monkeypatch.setattr(main, "create_flight_model", broken)
    monkeypatch.setattr(main, "create_input", lambda settings: RecordingInput())
    assert main.main(["--offscreen", "--frames", "1"]) == 2
    assert "mass.toml: mass_kg is missing" in capsys.readouterr().err


@pytest.mark.parametrize(("aircraft", "has_glass"), [("f16", True), ("f22_inspired", False)])
def test_the_hud_is_attached_to_the_cockpit_glass(monkeypatch, tmp_path, aircraft, has_glass):
    made = {}
    real_ui, real_world = main.create_ui, main.create_world_view

    def world(base, settings, name):
        made["world"] = real_world(base, settings, aircraft)
        return made["world"]

    def ui(base, glass):
        made["glass"], made["ui"] = glass, real_ui(base, glass)
        made["ui"].hud.attachNewNode("symbols")
        made["ui"].update = lambda frame: made.update(top=made["ui"].hud.getAncestors())
        return made["ui"]

    monkeypatch.setattr(main, "create_world_view", world)
    monkeypatch.setattr(main, "create_ui", ui)
    monkeypatch.setattr(main, "create_input", lambda settings: RecordingInput())
    main.run(CONFIG, max_frames=1, offscreen=True)
    if has_glass:
        assert made["glass"].lower_left[0] < 0 < made["glass"].lower_right[0]
        assert made["glass"].lower_left[2] < made["glass"].upper_left[2]
        assert "hud_root" in [node.getName() for node in made["top"]]
    else:
        assert made["glass"] is None
        assert len(made["top"]) == 1  # attached to nothing
