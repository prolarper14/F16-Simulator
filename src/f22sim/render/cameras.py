"""Chase and cockpit cameras."""

from math import atan2, cos, exp, hypot, sin

from panda3d.core import LVector3f

from f22sim.contracts import Quaternion, SimSnapshot, Vector3
from f22sim.contracts.rotations import body_to_world, normalise
from f22sim.render.cockpit import EYE
from f22sim.render.frames import panda_from_flight, panda_quaternion

# All tuned by eye.
CHASE_BEHIND_ABOVE_M = (27.0, 6.2)  # suits an aircraft 19 m long
_LOOK_DOWN_RAD = 0.13
_FOLLOW_TIME_S = (0.40, 0.22, 0.22)  # how slowly the camera follows roll, pitch and yaw
_MOST_LAG_RAD = (1.1, 0.30, 0.30)
_LOWEST_CAMERA_M = 1.5
_JUMP_RAD_PER_S = 25.0  # nothing flies like this: the flight must have been restarted


def rotation_between(a: Quaternion, b: Quaternion) -> Vector3:
    """The turn from attitude a to b, about a's own forward, right and down axes (radians)."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    w = aw * bw + ax * bx + ay * by + az * bz
    x = aw * bx - ax * bw - ay * bz + az * by
    y = aw * by + ax * bz - ay * bw - az * bx
    z = aw * bz - ax * by + ay * bx - az * bw
    sign = 1.0 if w >= 0 else -1.0  # take the short way round
    length = hypot(x, y, z)
    if length < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * atan2(length, sign * w)
    return (angle * sign * x / length, angle * sign * y / length, angle * sign * z / length)


def turned(attitude: Quaternion, turn_rad: Vector3) -> Quaternion:
    """`attitude` after a turn about its own axes."""
    angle = hypot(*turn_rad)
    if angle < 1e-12:
        return attitude
    s = sin(angle / 2) / angle
    bw, (bx, by, bz) = cos(angle / 2), (s * v for v in turn_rad)
    aw, ax, ay, az = attitude
    return normalise(
        (
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        )
    )


class ChaseCamera:
    """Follows behind the aircraft, a moment late, so that you can see it turn.

    The camera stays rigidly at the same distance, and only its *direction* lags. We
    store that lag as an angle about each aircraft axis. This has no special case
    when flying straight up or upside down, unlike cameras that keep the horizon level.

    Time comes from the simulation, not the screen: motion stays smooth when frames
    are uneven, and a paused simulation automatically freezes the camera.
    """

    def __init__(self) -> None:
        self._lag_rad: Vector3 = (0.0, 0.0, 0.0)
        self._previous: SimSnapshot | None = None

    def update(self, snapshot: SimSnapshot) -> Quaternion:
        """Return the camera's attitude."""
        now, before = snapshot, self._previous
        self._previous = now
        if before is None or now.time_s < before.time_s:
            self._lag_rad = (0.0, 0.0, 0.0)  # first frame, or the flight was restarted
        elif now.time_s > before.time_s:
            dt = now.time_s - before.time_s
            turn = rotation_between(before.state.attitude, now.state.attitude)
            if hypot(*turn) > max(_JUMP_RAD_PER_S * dt, 0.05):
                self._lag_rad = (0.0, 0.0, 0.0)
            else:
                self._lag_rad = tuple(map(_follow, self._lag_rad, turn, _FOLLOW_TIME_S,
                                          _MOST_LAG_RAD, [dt] * 3))  # fmt: skip
        return turned(now.state.attitude, self._lag_rad)


def _follow(lag: float, turn: float, follow_time_s: float, most: float, dt: float) -> float:
    """Let the lag fade while the aircraft turns away by `turn` during `dt`.

    This is the exact answer for a steady turn, so 30 and 144 frames per second look
    the same.
    """
    keep = exp(-dt / follow_time_s)
    lag = lag * keep - turn * (1.0 - keep) * follow_time_s / dt
    return max(-most, min(most, lag))


def chase_position(
    camera_attitude: Quaternion,
    altitude_m: float,
    behind_above_m: tuple[float, float] = CHASE_BEHIND_ABOVE_M,
) -> LVector3f:
    """Relative to the aircraft. Never below the ground."""
    behind, above = behind_above_m
    x, y, z = panda_from_flight(body_to_world(camera_attitude, (-behind, 0.0, -above)))
    return LVector3f(x, y, max(z, _LOWEST_CAMERA_M - altitude_m))


def place_chase_camera(
    camera,
    attitude: Quaternion,
    altitude_m: float,
    behind_above_m: tuple[float, float] = CHASE_BEHIND_ABOVE_M,
) -> None:
    camera.setPos(chase_position(attitude, altitude_m, behind_above_m))
    camera.setQuat(panda_quaternion(turned(attitude, (0.0, -_LOOK_DOWN_RAD, 0.0))))


def place_cockpit_camera(camera, attitude: Quaternion) -> None:
    quaternion = panda_quaternion(attitude)
    camera.setPos(quaternion.xform(LVector3f(*EYE)))
    camera.setQuat(quaternion)
