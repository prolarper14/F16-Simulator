"""The only place that converts between flight axes and Panda3D axes.

    Flight (body):  x forward, y right, z down.    World: north, east, down.
    Panda3D model:  x right,   y forward, z up.    World: x east, y north, z up.

Both conversions are the same swap: exchange the first two numbers and negate the
third. That swap is a real rotation (not a mirror image), so attitudes convert
just as simply.

The "floating origin" is here too. Graphics cards use small numbers with about seven
digits, so far from zero they can no longer tell nearby points apart and the
picture shakes. We therefore subtract the origin first, in Python's more precise
numbers, and give Panda3D only the small difference.
"""

from math import floor

from panda3d.core import LQuaternionf, LVector3f

from f22sim.contracts import Quaternion, Vector3


def panda_from_flight(v: Vector3) -> Vector3:
    """(north, east, down) to (east, north, up), or (forward, right, down) to (right, forward, up).

    Stays in Python numbers, so nothing is rounded yet.
    """
    x, y, z = v
    return (y, x, -z)


def panda_offset(position_ned_m: Vector3, origin_ned_m: Vector3) -> LVector3f:
    """Where a world position is on screen, measured from the floating origin."""
    n, e, d = (p - o for p, o in zip(position_ned_m, origin_ned_m, strict=True))
    return LVector3f(*panda_from_flight((n, e, d)))


def panda_quaternion(attitude: Quaternion) -> LQuaternionf:
    """The attitude for an aircraft model or camera (x right, y forward, z up)."""
    w, x, y, z = attitude
    return LQuaternionf(w, y, x, -z)


def split_into_cells(position_m: float, cell_size_m: float) -> tuple[int, float]:
    """Return which cell a position is in, and the distance from the start of that cell.

    The distance is always small, however far the aircraft has flown. Repeating
    textures and scenery tiles use it.
    """
    cell = floor(position_m / cell_size_m)
    return cell, position_m - cell * cell_size_m
