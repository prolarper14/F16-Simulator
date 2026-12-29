from pathlib import Path

import pytest

from f22sim.app.keys import KeyTracker
from f22sim.config import load_control_settings


@pytest.fixture
def tracker():
    return KeyTracker(load_control_settings(Path(__file__).parents[2] / "config").keys)


def test_a_press_is_reported_once_but_held_until_released(tracker):
    tracker.key_down("shift")
    first, second = tracker.sample(), tracker.sample()
    assert first.pressed == first.held == second.held == {"throttle_up"}
    assert second.pressed == set()
    tracker.key_up("shift")
    assert tracker.sample().held == set()


def test_a_tap_between_two_frames_is_not_lost(tracker):
    tracker.key_down("p")
    tracker.key_up("p")
    assert tracker.sample().pressed == {"pause"}


def test_losing_focus_releases_everything(tracker):
    tracker.key_down("shift")
    tracker.release_all()
    assert tracker.sample().held == set()
