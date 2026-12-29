from math import pi, radians

import pytest

from f22sim.contracts.rotations import (
    blend_quaternions,
    body_to_world,
    euler_from_quaternion,
    normalise,
    quaternion_from_euler,
    world_to_body,
)

RIGHT_ANGLE = pi / 2
FORWARD = (1.0, 0.0, 0.0)
RIGHT_WING = (0.0, 1.0, 0.0)


def close(expected):
    return pytest.approx(expected, abs=1e-12)


def test_heading_east_points_the_nose_east():
    assert body_to_world(quaternion_from_euler(0, 0, RIGHT_ANGLE), FORWARD) == close((0, 1, 0))


def test_positive_pitch_points_the_nose_up():
    # Up is negative down.
    assert body_to_world(quaternion_from_euler(0, RIGHT_ANGLE, 0), FORWARD) == close((0, 0, -1))


def test_positive_roll_puts_the_right_wing_down():
    assert body_to_world(quaternion_from_euler(RIGHT_ANGLE, 0, 0), RIGHT_WING) == close((0, 0, 1))


@pytest.mark.parametrize("roll", [-170, -30, 0, 95])
@pytest.mark.parametrize("pitch", [-80, 0, 45])
@pytest.mark.parametrize("heading", [-120, 0, 60])
def test_euler_angles_survive_a_round_trip(roll, pitch, heading):
    angles = (radians(roll), radians(pitch), radians(heading))
    assert euler_from_quaternion(quaternion_from_euler(*angles)) == close(angles)


def test_world_to_body_undoes_body_to_world():
    q = quaternion_from_euler(0.3, -0.7, 2.0)
    vector = (3.0, -4.0, 5.0)
    assert world_to_body(q, body_to_world(q, vector)) == close(vector)


def test_blend_goes_half_way():
    a = quaternion_from_euler(0.0, 0, 0)
    b = quaternion_from_euler(0.2, 0, 0)
    assert euler_from_quaternion(blend_quaternions(a, b, 0.5)) == close((0.1, 0, 0))


def test_blend_treats_opposite_signs_as_the_same_attitude():
    a = quaternion_from_euler(0.1, 0.2, 0.3)
    w, x, y, z = a
    assert blend_quaternions(a, (-w, -x, -y, -z), 0.5) == close(a)


def test_zero_quaternion_is_rejected():
    with pytest.raises(ValueError):
        normalise((0.0, 0.0, 0.0, 0.0))
