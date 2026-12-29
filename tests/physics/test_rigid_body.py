"""Newton's laws alone, without an aircraft."""

from math import hypot

import pytest

from f22sim.contracts.rotations import body_to_world, normalise, quaternion_from_euler
from f22sim.physics.rigid_body import Inertia, motion, rk4_step

GRAVITY = 9.80665
MASS = 9000.0
INERTIA = Inertia(12875.0, 75674.0, 85552.0, 1331.0)
NOTHING = (0.0, 0.0, 0.0)
TILTED = quaternion_from_euler(0.4, -0.3, 2.0)


def fly(state, seconds, step_s=1 / 120, force=NOTHING, moment=NOTHING, gravity=GRAVITY, spin=0.0):
    def rates(state, _fraction):
        return motion(state, force, moment, MASS, INERTIA, gravity, spin)

    for _ in range(round(seconds / step_s)):
        state = rk4_step(rates, state, step_s)
    return state


def angular_momentum_world(state):
    p, q, r = state[10:13]
    body = (
        INERTIA.xx_kgm2 * p - INERTIA.xz_kgm2 * r,
        INERTIA.yy_kgm2 * q,
        INERTIA.zz_kgm2 * r - INERTIA.xz_kgm2 * p,
    )
    return body_to_world(state[6:10], body)


def spin_energy(state):
    p, q, r = state[10:13]
    i = INERTIA
    return 0.5 * (i.xx_kgm2 * p * p + i.yy_kgm2 * q * q + i.zz_kgm2 * r * r) - i.xz_kgm2 * p * r


def test_free_fall_follows_basic_physics():
    """Distance = v t + g t2 / 2, even while tumbling, because rotation has no effect on it."""
    start = (0.0, 0.0, -5000.0, 100.0, 5.0, -20.0, *TILTED, 0.5, -0.3, 0.2)
    north, east, down = body_to_world(TILTED, (100.0, 5.0, -20.0))
    seconds = 10.0
    end = fly(start, seconds)
    expected = (
        north * seconds,
        east * seconds,
        -5000.0 + down * seconds + 0.5 * GRAVITY * seconds**2,
    )
    assert end[:3] == pytest.approx(expected, abs=1e-4)
    velocity = body_to_world(end[6:10], end[3:6])
    assert velocity == pytest.approx((north, east, down + GRAVITY * seconds), abs=1e-5)


def test_energy_and_angular_momentum_are_conserved():
    """A minute of tumbling with nothing acting on it. Tolerance: one part in a million."""
    start = (0.0, 0.0, 0.0, 200.0, 0.0, 0.0, *TILTED, 1.5, 0.8, -0.6)
    after_2_s = fly(start, 2.0, gravity=0.0)
    assert after_2_s[10:13] != pytest.approx(start[10:13], abs=0.2)  # it really does tumble
    end = fly(start, 60.0, gravity=0.0)
    assert spin_energy(end) == pytest.approx(spin_energy(start), rel=1e-6)
    size = hypot(*angular_momentum_world(start))
    assert angular_momentum_world(end) == pytest.approx(
        angular_momentum_world(start), abs=1e-6 * size
    )
    assert hypot(*end[3:6]) == pytest.approx(200.0, rel=1e-6)
    assert hypot(*end[6:10]) == pytest.approx(1.0, abs=1e-12)


def test_total_energy_is_conserved_while_falling():
    start = (0.0, 0.0, -9000.0, 200.0, 0.0, 10.0, *TILTED, 0.4, 0.3, -0.2)
    end = fly(start, 30.0)

    def energy(state):
        return 0.5 * MASS * hypot(*state[3:6]) ** 2 - MASS * GRAVITY * state[2]

    assert energy(end) == pytest.approx(energy(start), rel=1e-6)


@pytest.mark.parametrize("axis", [0, 1, 2])
def test_moments_and_forces_push_the_right_way(axis):
    push = tuple(1000.0 if i == axis else 0.0 for i in range(3))
    level = (0.0,) * 6 + (1.0, 0.0, 0.0, 0.0) + NOTHING
    assert motion(level, push, NOTHING, MASS, INERTIA, 0.0)[3 + axis] == pytest.approx(
        1000.0 / MASS
    )
    assert motion(level, NOTHING, push, MASS, INERTIA, 0.0)[10 + axis] > 0


def test_a_spinning_engine_acts_as_a_gyroscope():
    """Pitching up with a clockwise engine swings the nose right, and yawing right drops it."""
    pitching = (0.0,) * 6 + (1.0, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
    yawing = (0.0,) * 6 + (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.1)
    assert motion(pitching, NOTHING, NOTHING, MASS, INERTIA, 0.0, 217.0)[12] > 0
    assert motion(yawing, NOTHING, NOTHING, MASS, INERTIA, 0.0, 217.0)[11] < 0


def test_halving_the_step_makes_the_error_sixteen_times_smaller():
    start = (0.0, 0.0, 0.0, 200.0, 0.0, 0.0, *normalise(TILTED), 2.0, 1.0, -1.0)
    exact = fly(start, 4.0, step_s=1 / 1000)

    def error(step_s):
        end = fly(start, 4.0, step_s=step_s)
        return hypot(*(a - b for a, b in zip(end[:3], exact[:3], strict=True)))

    assert 12 < error(0.05) / error(0.025) < 20
