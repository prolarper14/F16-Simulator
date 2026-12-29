from dataclasses import replace
from math import radians

import pytest

from f22sim.input.mapping import tilt_to_command, wrap_angle


@pytest.fixture
def joystick(settings):
    return replace(settings.joystick, dead_zone_rad=radians(2), max_tilt_rad=radians(32), curve=0.0)


def command(joystick, angle_deg, centre_deg=0.0, inverted=False):
    return tilt_to_command(radians(angle_deg), radians(centre_deg), inverted, joystick)


@pytest.mark.parametrize(
    ("angle_deg", "expected"),
    [(0, 0), (1.9, 0), (-1.9, 0), (17, 0.5), (-17, -0.5), (32, 1), (60, 1), (-60, -1)],
)
def test_dead_zone_range_and_clamp(joystick, angle_deg, expected):
    assert command(joystick, angle_deg) == pytest.approx(expected)


def test_there_is_no_jump_at_the_edge_of_the_dead_zone(joystick):
    assert 0 < command(joystick, 2.01) < 0.001


def test_measured_from_the_centre(joystick):
    assert command(joystick, 27, centre_deg=10) == pytest.approx(0.5)


def test_inversion(joystick):
    assert command(joystick, 17, inverted=True) == pytest.approx(-0.5)


def test_wraps_at_180_degrees(joystick):
    assert command(joystick, -173, centre_deg=170) == pytest.approx(0.5)
    assert command(joystick, 170, centre_deg=-173) == pytest.approx(-0.5)
    assert wrap_angle(radians(358)) == pytest.approx(radians(-2))


def test_curve_is_gentle_near_the_centre_and_keeps_full_range(joystick):
    gentle = replace(joystick, curve=1.0)
    assert command(gentle, 17) == pytest.approx(0.125)
    assert command(gentle, -17) == pytest.approx(-0.125)
    assert command(gentle, 32) == pytest.approx(1.0)
    assert command(replace(joystick, curve=0.5), 17) == pytest.approx(0.3125)
