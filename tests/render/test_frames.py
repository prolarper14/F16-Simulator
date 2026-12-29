from math import radians

import pytest
from panda3d.core import LVector3f, NodePath

from f22sim.contracts.rotations import body_to_world, quaternion_from_euler
from f22sim.render.frames import (
    panda_from_flight,
    panda_offset,
    panda_quaternion,
    split_into_cells,
)
from f22sim.render.land import LAYERS, SQUARE_M, layer_offset, scenery_position
from f22sim.render.sky import CLOUD_SQUARE_M, cloud_position

# Panda3D model axes: x right, y forward, z up. World: x east, y north, z up.
NOSE, RIGHT_WING, TOP = (0, 1, 0), (1, 0, 0), (0, 0, 1)
FAR = (100_000.0, -100_000.0, -3000.0)


def direction(model_vector, roll=0.0, pitch=0.0, heading=0.0):
    """Where part of a real Panda3D node points, in Panda3D's world."""
    world = NodePath("world")
    aircraft = world.attachNewNode("aircraft")
    aircraft.setQuat(
        panda_quaternion(quaternion_from_euler(radians(roll), radians(pitch), radians(heading)))
    )
    return tuple(world.getRelativeVector(aircraft, LVector3f(*model_vector)))


def test_level_and_north_changes_nothing():
    assert direction(NOSE) == pytest.approx((0, 1, 0), abs=1e-6)
    assert direction(RIGHT_WING) == pytest.approx((1, 0, 0), abs=1e-6)
    assert direction(TOP) == pytest.approx((0, 0, 1), abs=1e-6)


def test_nose_up_points_the_nose_at_the_sky():
    x, y, z = direction(NOSE, pitch=30)
    assert (x, y, z) == pytest.approx((0, 0.8660254, 0.5), abs=1e-6)


def test_right_bank_lowers_the_right_wing():
    assert direction(RIGHT_WING, roll=30)[2] == pytest.approx(-0.5, abs=1e-6)
    assert direction(TOP, roll=30)[0] == pytest.approx(0.5, abs=1e-6)  # the top leans east


def test_heading_east_points_the_nose_east():
    assert direction(NOSE, heading=90) == pytest.approx((1, 0, 0), abs=1e-6)
    assert direction(RIGHT_WING, heading=90) == pytest.approx((0, -1, 0), abs=1e-6)  # south


@pytest.mark.parametrize(
    "angles", [(20, 30, 40), (-75, 60, 200), (170, -45, 300), (90, 89, 10), (180, 0, 180)]
)
@pytest.mark.parametrize("body", [(1, 0, 0), (0, 1, 0), (0, 0, 1), (0.3, -0.7, 0.2)])
def test_combined_attitudes_match_the_contract(angles, body):
    attitude = quaternion_from_euler(*map(radians, angles))
    expected = panda_from_flight(body_to_world(attitude, body))
    assert direction(panda_from_flight(body), *angles) == pytest.approx(expected, abs=1e-5)


def test_positions_are_measured_from_the_origin():
    offset = panda_offset((110.0, 220.0, -330.0), (100.0, 200.0, -300.0))
    assert tuple(offset) == (20.0, 10.0, 30.0)  # east, north, up


def test_millimetres_survive_1000_km_from_the_start():
    origin = (1_000_000.0, 1_000_000.0, -3000.0)
    moved = (1_000_000.001, 1_000_000.002, -3000.003)
    assert tuple(panda_offset(moved, origin)) == pytest.approx((0.002, 0.001, 0.003), abs=1e-6)


@pytest.mark.parametrize("position", [0.0, 12.5, -12.5, 100_000.7, -99_999.9])
def test_cells_cover_negative_and_distant_positions(position):
    cell, inside = split_into_cells(position, 1000.0)
    assert 0 <= inside < 1000
    assert cell * 1000.0 + inside == pytest.approx(position)


def shortest(difference):
    return (difference + 0.5) % 1.0 - 0.5  # pictures repeat, so 0.99 to 0.01 is a small step


@pytest.mark.parametrize("layer", LAYERS)
def test_ground_pictures_slide_exactly_100_km_out(layer):
    size, turn = LAYERS[layer]
    north, east, _ = FAR
    before = layer_offset(north, east, size, turn)
    after = layer_offset(north + 0.01, east, size, turn)  # 1 cm further
    moved = [shortest(b - a) * size for a, b in zip(before, after, strict=True)]
    assert moved[0] ** 2 + moved[1] ** 2 == pytest.approx(0.01**2, rel=1e-4)


@pytest.mark.parametrize(
    ("place", "size"), [(scenery_position, SQUARE_M), (cloud_position, CLOUD_SQUARE_M)]
)
def test_repeated_squares_stay_put_in_the_world(place, size):
    """Fly across a square's edge, 100 km out. Every tree and cloud must keep its place."""
    remainders = []
    for step in range(200):
        north, east = FAR[0] + step * 0.37 - 30.0, FAR[1] + step * 0.21 - 20.0
        corner = place((north, east, FAR[2]))
        # The corner's real position must always be a whole number of squares.
        for real in (corner.x + east, corner.y + north):
            remainders.append(abs(real / size - round(real / size)) * size)
    assert max(remainders) < 0.002  # metres
