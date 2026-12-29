"""Behaviour of the air forces at any angle, including those outside the tables."""

from math import cos, radians, sin
from pathlib import Path

import pytest

from f22sim.physics.aerodynamics import Surfaces, forces_and_moments
from f22sim.physics.aircraft_data import load_aircraft

AERO = load_aircraft(Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation").aero
SPEED = 100.0
WHOLE_CIRCLE = [i / 10 for i in range(-1800, 1801)]
OUTSIDE = [a for a in range(-180, 181) if not -10 <= a <= 45]


def loads(alpha_deg, rates=(0.0, 0.0, 0.0), beta_deg=0.0, surfaces=Surfaces()):  # noqa: B008
    force, moment = forces_and_moments(
        AERO, 1.0, SPEED, radians(alpha_deg), radians(beta_deg), rates, surfaces
    )
    return (*force, *moment)


@pytest.mark.parametrize("rates", [(0.0, 0.0, 0.0), (0.3, -0.3, 0.3)])
def test_forces_never_jump_as_the_aircraft_turns_all_the_way_round(rates):
    """In 0.1 degree steps. The limits lie just above the steepest slopes: 1430 N, 1252 Nm."""
    surfaces = Surfaces(tail=0.2, aileron=0.2, rudder=0.2)
    previous = loads(180.0, rates, 10.0, surfaces)
    for alpha_deg in WHOLE_CIRCLE:
        current = loads(alpha_deg, rates, 10.0, surfaces)
        changes = [abs(a - b) for a, b in zip(current, previous, strict=True)]
        assert max(changes[:3]) < 1500, alpha_deg
        assert max(changes[3:]) < 1300, alpha_deg
        previous = current


def test_beyond_the_tables_air_resists_the_motion_and_turns_the_nose_into_the_wind():
    for alpha_deg in OUTSIDE:
        x_n, _, z_n, _, pitch_nm, _ = loads(alpha_deg)
        alpha = radians(alpha_deg)
        assert x_n * cos(alpha) + z_n * sin(alpha) < 0, alpha_deg
        if abs(alpha_deg) != 180 and not -40 < alpha_deg < 75:
            assert pitch_nm * sin(alpha) < 0, alpha_deg
    assert loads(180)[0] > 5000  # flying backwards is braked


def test_the_change_to_the_rough_shape_is_gradual():
    """Halfway through the 30 degree blend, half of each is used."""
    edge, middle = loads(45), loads(60)
    push = 0.5 * SPEED**2 * AERO.wing_area_m2
    rough_z = push * -2.14 * sin(radians(60))
    assert middle[2] == pytest.approx((edge[2] + rough_z) / 2)
    assert loads(75)[2] == pytest.approx(push * -2.14 * sin(radians(75)))


@pytest.mark.parametrize("alpha_deg", [-180, -120, -45, 0, 30, 80, 120, 180])
@pytest.mark.parametrize("axis", [0, 1, 2])
def test_rotation_is_always_damped(alpha_deg, axis):
    rates = tuple(0.5 if i == axis else 0.0 for i in range(3))
    change = loads(alpha_deg, rates)[3 + axis] - loads(alpha_deg)[3 + axis]
    assert change < -100
