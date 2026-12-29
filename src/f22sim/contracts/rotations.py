"""Quaternion helpers shared by all modules, so the convention exists only once.

Quaternions are (w, x, y, z) and turn body vectors into world (NED) vectors.
"""

from math import asin, atan2, cos, hypot, sin

from f22sim.contracts.types import Quaternion, Vector3


def normalise(q: Quaternion) -> Quaternion:
    length = hypot(*q)
    if length == 0.0:
        raise ValueError("a zero quaternion has no direction")
    w, x, y, z = q
    return (w / length, x / length, y / length, z / length)


def quaternion_from_euler(roll_rad: float, pitch_rad: float, heading_rad: float) -> Quaternion:
    """Aircraft order: turn to the heading, then pitch, then roll."""
    cr, sr = cos(roll_rad / 2), sin(roll_rad / 2)
    cp, sp = cos(pitch_rad / 2), sin(pitch_rad / 2)
    ch, sh = cos(heading_rad / 2), sin(heading_rad / 2)
    return (
        cr * cp * ch + sr * sp * sh,
        sr * cp * ch - cr * sp * sh,
        cr * sp * ch + sr * cp * sh,
        cr * cp * sh - sr * sp * ch,
    )


def euler_from_quaternion(q: Quaternion) -> Vector3:
    """Return (roll, pitch, heading) in radians; heading is -pi to pi.

    Within a hair of straight up or down, roll and heading cannot be told apart.
    Use this for displays, never for physics.
    """
    w, x, y, z = normalise(q)
    roll = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    heading = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return (roll, pitch, heading)


def body_to_world(q: Quaternion, v: Vector3) -> Vector3:
    """Rotate a body vector into world axes. `q` must have length 1."""
    w, x, y, z = q
    vx, vy, vz = v
    # t = 2 * cross(q_vector, v); result = v + w * t + cross(q_vector, t)
    tx = 2 * (y * vz - z * vy)
    ty = 2 * (z * vx - x * vz)
    tz = 2 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def world_to_body(q: Quaternion, v: Vector3) -> Vector3:
    """Rotate a world vector into body axes. `q` must have length 1."""
    w, x, y, z = q
    return body_to_world((w, -x, -y, -z), v)


def blend_quaternions(a: Quaternion, b: Quaternion, fraction: float) -> Quaternion:
    """Blend two nearby attitudes. q and -q are the same attitude, so take the short way."""
    sign = 1.0 if sum(i * j for i, j in zip(a, b, strict=True)) >= 0.0 else -1.0
    w, x, y, z = (i + (sign * j - i) * fraction for i, j in zip(a, b, strict=True))
    return normalise((w, x, y, z))
