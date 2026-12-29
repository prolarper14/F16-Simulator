import shutil
from math import radians
from pathlib import Path

import pytest

from f22sim.config import (
    ConfigError,
    load_control_settings,
    load_graphics_settings,
    load_sim_settings,
)

SHIPPED = Path(__file__).parents[2] / "config"


@pytest.fixture
def config_dir(tmp_path):
    for file in SHIPPED.glob("*.toml"):
        shutil.copy(file, tmp_path)
    return tmp_path


def edit(config_dir, name, old, new):
    path = config_dir / name
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def test_shipped_files_are_valid():
    assert load_sim_settings(SHIPPED).simulation.step_hz == 120
    assert load_control_settings(SHIPPED).keys.throttle_up == "shift"
    assert load_graphics_settings(SHIPPED).view.quality == "medium"


def test_degrees_become_radians():
    assert load_control_settings(SHIPPED).joystick.max_tilt_rad == pytest.approx(radians(35))


@pytest.mark.parametrize(
    ("old", "new", "problem"),
    [
        ("step_hz = 120", "step_hz = 5", "simulation.step_hz must be between 60 and 1000"),
        ("step_hz = 120", "step_hz = 120.5", "simulation.step_hz must be a whole number"),
        ("step_hz = 120", "step_hz = true", "simulation.step_hz must be a whole number"),
        ("step_hz = 120", "", "simulation.step_hz is missing"),
        ("step_hz = 120", "step_hz = 120\nstep = 1", "simulation.step is not a known setting"),
        ("fuel_kg = 2000.0", "fuel_kg = nan", "start.fuel_kg must be a normal number"),
        ("fuel_kg = 2000.0", 'fuel_kg = "half"', "start.fuel_kg must be a number"),
        ("heading_deg = 0.0", "heading_deg = 400", "start.heading_deg must be between"),
        ("[start]", "[begin]", "start is missing"),
        ("step_hz = 120", "step_hz = ", "not valid TOML"),
    ],
)
def test_mistakes_name_the_file_and_setting(config_dir, old, new, problem):
    edit(config_dir, "sim.toml", old, new)
    with pytest.raises(ConfigError) as error:
        load_sim_settings(config_dir)
    assert "sim.toml" in str(error.value)
    assert problem in str(error.value)


def test_unknown_choice_lists_the_choices(config_dir):
    edit(config_dir, "graphics.toml", '"medium"', '"ultra"')
    with pytest.raises(ConfigError, match="low, medium, high"):
        load_graphics_settings(config_dir)


def test_one_key_cannot_have_two_actions(config_dir):
    edit(config_dir, "controls.toml", 'pause = "p"', 'pause = "b"')
    with pytest.raises(ConfigError, match="keys.pause and keys.afterburner both use 'b'"):
        load_control_settings(config_dir)


def test_dead_zone_must_be_smaller_than_full_tilt(config_dir):
    edit(config_dir, "controls.toml", "max_tilt_deg = 35.0", "max_tilt_deg = 10")
    edit(config_dir, "controls.toml", "dead_zone_deg = 2.0", "dead_zone_deg = 10")
    with pytest.raises(ConfigError, match="dead_zone_deg must be less than"):
        load_control_settings(config_dir)


def test_missing_file(tmp_path):
    with pytest.raises(ConfigError, match="cannot read this file"):
        load_sim_settings(tmp_path)
