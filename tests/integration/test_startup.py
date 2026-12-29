"""Starts the real program, without showing a window or opening the joystick port."""

import shutil
import subprocess
import sys
from pathlib import Path

import pytest

SHIPPED = Path(__file__).parents[2] / "config"


@pytest.fixture
def config(tmp_path):
    folder = tmp_path / "config"
    shutil.copytree(SHIPPED, folder)
    edit(folder / "controls.toml", "enabled = true", "enabled = false")
    return folder


def edit(path, old, new):
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def start(config, frames=1):
    arguments = ["--config", config, "--offscreen", "--frames", frames]
    return subprocess.run(
        [sys.executable, "-m", "f22sim.app.main", *map(str, arguments)],
        capture_output=True,
        text=True,
        timeout=60,
    )


def test_runs_and_closes_cleanly(config):
    result = start(config, frames=30)
    assert result.returncode == 0, result.stderr
    assert "error" not in (result.stdout + result.stderr).lower()


@pytest.mark.parametrize(
    ("file", "old", "new", "message"),
    [
        ("sim.toml", "step_hz = 120", "step_hz = 1", "simulation.step_hz must be between"),
        ("sim.toml", '"f16"', '"ufo"', "simulation.aircraft is 'ufo'"),
        ("controls.toml", '"escape"', '"esc"', "keys.quit is 'esc'"),
        ("controls.toml", 'pause = "p"', 'pause = "P"', "keys.pause is 'P'"),
    ],
)
def test_mistakes_are_explained_without_a_traceback(config, file, old, new, message):
    edit(config / file, old, new)
    result = start(config)
    assert result.returncode == 2
    assert file in result.stderr
    assert message in result.stderr
    assert "Traceback" not in result.stderr
