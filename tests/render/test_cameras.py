from math import degrees, hypot, radians

import pytest
from panda3d.core import LVector3f

from f22sim.contracts.rotations import body_to_world, quaternion_from_euler
from f22sim.render.cameras import ChaseCamera, chase_position, rotation_between, turned


def lag_deg(camera_attitude, frame):
    return tuple(map(degrees, rotation_between(frame.snapshot.state.attitude, camera_attitude)))


def fly(make_frame, times, **rates_deg_per_s):
    """Fly with steady rates; return how far the camera lags at each time, in degrees."""
    camera, lags = ChaseCamera(), []
    for t in times:
        frame = make_frame(time_s=t, **{k: v * t for k, v in rates_deg_per_s.items()})
        lags.append(lag_deg(camera.update(frame.snapshot), frame))
    return lags


def test_rotation_helpers_are_each_others_inverse():
    a = quaternion_from_euler(0.4, 0.9, 2.0)
    turn = (0.3, -0.2, 0.5)
    assert rotation_between(a, turned(a, turn)) == pytest.approx(turn)
    assert rotation_between(a, tuple(-v for v in a)) == pytest.approx((0, 0, 0), abs=1e-9)


def test_camera_falls_behind_a_roll_then_catches_up(make_frame):
    camera = ChaseCamera()
    for i in range(60):
        frame = make_frame(roll=i, time_s=i / 60)
        attitude = camera.update(frame.snapshot)
    assert -40 < lag_deg(attitude, frame)[0] < -10  # still rolled less than the aircraft
    for i in range(60, 300):
        frame = make_frame(roll=59, time_s=i / 60)
        attitude = camera.update(frame.snapshot)
    assert lag_deg(attitude, frame) == pytest.approx((0, 0, 0), abs=0.1)


@pytest.mark.parametrize("rates", [{"roll": 90}, {"pitch": 15}, {"heading": 12}])
def test_the_view_does_not_depend_on_the_frame_rate(make_frame, rates):
    slow = fly(make_frame, [i / 30 for i in range(61)], **rates)
    fast = fly(make_frame, [i / 144 for i in range(289)], **rates)
    assert slow[-1] == pytest.approx(fast[-1], abs=0.01)


def test_uneven_frames_do_not_shake_the_camera(make_frame):
    times = [0.0]
    for i in range(300):
        times.append(times[-1] + (0.008 if i % 3 else 0.034))
    lags = [lag[0] for lag in fly(make_frame, times, roll=60)][-100:]
    assert max(lags) - min(lags) < 0.01  # degrees


@pytest.mark.parametrize("motion", [{"pitch": 40.0}, {"roll": 300.0}, {"roll": 90, "pitch": 30}])
def test_loops_and_rolls_never_flip_the_camera(make_frame, motion):
    camera, previous = ChaseCamera(), None
    for i in range(1500):  # 25 seconds: several loops, through straight up and down
        frame = make_frame(time_s=i / 60, **{k: v * i / 60 for k, v in motion.items()})
        attitude = camera.update(frame.snapshot)
        if previous is not None:
            assert hypot(*rotation_between(previous, attitude)) < radians(12)
        previous = attitude
        # The aircraft is always in front of the camera.
        ahead = body_to_world(attitude, (1.0, 0.0, 0.0))
        to_aircraft = -chase_position(attitude, 5000.0)
        n, e, d = ahead
        assert LVector3f(e, n, -d).dot(to_aircraft) > 20


def test_a_paused_camera_stands_still(make_frame):
    camera = ChaseCamera()
    for i in range(30):
        frame = make_frame(roll=2 * i, time_s=i / 60)
        before = camera.update(frame.snapshot)
    for _ in range(100):
        assert camera.update(frame.snapshot) == before


def test_a_reset_puts_the_camera_straight_behind(make_frame):
    camera = ChaseCamera()
    for i in range(60):
        camera.update(make_frame(roll=3 * i, time_s=i / 60).snapshot)
    frame = make_frame(heading=90, time_s=0.0)  # restarted: time goes back to zero
    assert lag_deg(camera.update(frame.snapshot), frame) == pytest.approx((0, 0, 0), abs=1e-6)


def test_a_sudden_jump_in_attitude_is_not_followed(make_frame):
    camera = ChaseCamera()
    camera.update(make_frame(time_s=0.0).snapshot)
    frame = make_frame(roll=170, heading=120, time_s=1 / 60)
    assert lag_deg(camera.update(frame.snapshot), frame) == pytest.approx((0, 0, 0), abs=1e-6)


def test_the_camera_stays_above_the_ground():
    diving_away = quaternion_from_euler(0.0, radians(60), 0.0)  # nose up: camera swings low
    assert chase_position(diving_away, 10.0).z + 10.0 >= 1.0
