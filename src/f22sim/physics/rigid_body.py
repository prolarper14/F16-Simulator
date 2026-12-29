"""How a solid object moves: Newton's laws for position and rotation, and RK4 stepping.

Nothing here knows about aircraft. State order, SI units and radians:
    0-2 position north, east, down      3-5 velocity along body x, y, z
    6-9 attitude quaternion w, x, y, z  10-12 roll, pitch, yaw rates
Any further numbers (fuel, engine power) are handled by the caller.
"""

from collections.abc import Callable
from dataclasses import dataclass
from math import sqrt

from f22sim.contracts import Vector3
from f22sim.contracts.rotations import body_to_world

type State = tuple[float, ...]


@dataclass(frozen=True, slots=True)
class Inertia:
    """Resistance to rotation. xz is non-zero because nose and tail differ in height."""

    xx_kgm2: float
    yy_kgm2: float
    zz_kgm2: float
    xz_kgm2: float


def motion(
    state: State,
    force_body_n: Vector3,
    moment_body_nm: Vector3,
    mass_kg: float,
    inertia: Inertia,
    gravity_mps2: float,
    spin_momentum_kgm2ps: float = 0.0,
) -> State:
    """Rate of change of the first 13 state numbers.

    `force_body_n` excludes gravity. `spin_momentum_kgm2ps` belongs to parts that
    rotate about the body x axis (the engine), which act like a gyroscope.
    """
    _, _, _, u, v, w, qw, qx, qy, qz, p, q, r = state[:13]
    x_n, y_n, z_n = force_body_n
    roll_nm, pitch_nm, yaw_nm = moment_body_nm

    # Force = mass x acceleration. The body axes turn with the aircraft, which adds the
    # rate x velocity terms. The last factor of each line is gravity in body axes.
    acceleration = (
        r * v - q * w + x_n / mass_kg + gravity_mps2 * 2.0 * (qx * qz - qw * qy),
        p * w - r * u + y_n / mass_kg + gravity_mps2 * 2.0 * (qy * qz + qw * qx),
        q * u - p * v + z_n / mass_kg + gravity_mps2 * (qw * qw - qx * qx - qy * qy + qz * qz),
    )

    # Moment = rate of change of angular momentum, again seen from turning axes.
    ixx, iyy, izz, ixz = inertia.xx_kgm2, inertia.yy_kgm2, inertia.zz_kgm2, inertia.xz_kgm2
    hx = ixx * p - ixz * r + spin_momentum_kgm2ps
    hy = iyy * q
    hz = izz * r - ixz * p
    roll_nm -= q * hz - r * hy
    pitch_nm -= r * hx - p * hz
    yaw_nm -= p * hy - q * hx
    determinant = ixx * izz - ixz * ixz

    return (
        *body_to_world((qw, qx, qy, qz), (u, v, w)),
        *acceleration,
        # The quaternion turns at half the body rates.
        -0.5 * (qx * p + qy * q + qz * r),
        0.5 * (qw * p + qy * r - qz * q),
        0.5 * (qw * q + qz * p - qx * r),
        0.5 * (qw * r + qx * q - qy * p),
        (izz * roll_nm + ixz * yaw_nm) / determinant,
        pitch_nm / iyy,
        (ixz * roll_nm + ixx * yaw_nm) / determinant,
    )


def rk4_step(rate_of_change: Callable[[State, float], State], state: State, dt_s: float) -> State:
    """Advance one step with the classic fourth-order Runge-Kutta method.

    It samples the rate of change at the start, twice in the middle and at the end, and
    averages them. Halving the step makes the error about 16 times smaller.
    `rate_of_change(state, fraction)` receives how far through the step it is, 0 to 1.
    """
    half = 0.5 * dt_s
    k1 = rate_of_change(state, 0.0)
    k2 = rate_of_change(tuple([s + half * k for s, k in zip(state, k1, strict=True)]), 0.5)
    k3 = rate_of_change(tuple([s + half * k for s, k in zip(state, k2, strict=True)]), 0.5)
    k4 = rate_of_change(tuple([s + dt_s * k for s, k in zip(state, k3, strict=True)]), 1.0)
    sixth = dt_s / 6.0
    moved = [
        s + sixth * (a + 2.0 * (b + c) + d)
        for s, a, b, c, d in zip(state, k1, k2, k3, k4, strict=True)
    ]
    # Rounding slowly changes the quaternion's length, which must stay 1.
    length = sqrt(moved[6] ** 2 + moved[7] ** 2 + moved[8] ** 2 + moved[9] ** 2)
    for i in range(6, 10):
        moved[i] /= length
    return tuple(moved)
