from pathlib import Path

import pytest
import serial

from f22sim.config import load_control_settings

CONFIG = Path(__file__).parents[2] / "config"


@pytest.fixture(autouse=True)
def no_real_ports(monkeypatch):
    """Tests must never open a real port, whatever they do."""

    def refuse(*arguments, **options):
        raise AssertionError("a test tried to open a real serial port")

    monkeypatch.setattr(serial, "Serial", refuse)


@pytest.fixture
def settings():
    return load_control_settings(CONFIG)
