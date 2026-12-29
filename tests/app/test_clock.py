import pytest

from f22sim.app.clock import FixedStepClock


def steps_in_ten_seconds(frames_per_second):
    clock = FixedStepClock(120, 0.25)
    return sum(clock.advance(1 / frames_per_second) for _ in range(10 * frames_per_second))


@pytest.mark.parametrize("frames_per_second", [30, 60, 75, 120, 144, 240])
def test_frame_rate_does_not_change_the_number_of_steps(frames_per_second):
    assert steps_in_ten_seconds(frames_per_second) == 1200


def test_time_left_over_is_kept():
    clock = FixedStepClock(100, 0.25)
    assert clock.advance(0.015) == 1
    assert clock.fraction == pytest.approx(0.5)
    assert clock.advance(0.005) == 1
    assert clock.fraction == pytest.approx(0, abs=1e-6)


def test_a_long_freeze_is_capped():
    assert FixedStepClock(120, 0.25).advance(60) == 30
