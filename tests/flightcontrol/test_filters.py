from math import cos, exp, sin, sqrt

import pytest

from f22sim.flightcontrol.filters import FirstOrder, Schedule, SecondOrder


@pytest.mark.parametrize("step_hz", [60, 120, 1000])
def test_smoothing_follows_a_step_as_theory_says(step_hz):
    box = FirstOrder(0.0, 10.0, 10.0)
    for _ in range(step_hz // 10 * 2):  # 0.2 s
        value = box.update(1.0, 1 / step_hz)
    # The input is read as a ramp lasting one step, which is a delay of half a step.
    assert value == pytest.approx(1 - exp(-10 * (0.2 - 0.5 / step_hz)), abs=1e-3)


def test_lead_box_starts_high_and_ends_at_one():
    box = FirstOrder(3.0, 12.0, 12.0)
    first = box.update(1.0, 1e-6)
    assert first == pytest.approx(3.0, abs=1e-3)
    for _ in range(240):
        value = box.update(1.0, 1 / 120)
    assert value == pytest.approx(1.0, abs=1e-6)


def test_washout_forgets_a_constant_input():
    box = FirstOrder(1.0, 0.0, 1.0)
    assert box.update(5.0, 1e-9) == pytest.approx(5.0)
    for _ in range(1200):
        value = box.update(5.0, 1 / 120)
    assert value == pytest.approx(0.0, abs=1e-3)


@pytest.mark.parametrize("box", [FirstOrder(3, 12, 12), SecondOrder((4, 64, 6400), (80, 6400))])
def test_a_settled_box_stays_put(box):
    settled = box.settle(7.0)
    assert settled == pytest.approx(7.0)
    for dt_s in (0.001, 0.02, 0.0):
        assert box.update(7.0, dt_s) == pytest.approx(7.0)


def test_second_order_step_matches_theory():
    # 1 / (s^2 + 2 s + 101): a decaying oscillation with a known formula.
    box = SecondOrder((0, 0, 101), (2, 101))
    dt_s, steps = 0.0005, 1000
    for _ in range(steps):
        value = box.update(1.0, dt_s)
    t = (steps - 0.5) * dt_s
    expected = 1 - exp(-t) * (cos(10 * t) + sin(10 * t) / 10)
    assert value == pytest.approx(expected, abs=1e-4)


def test_nasa_notch_weakens_vibration_at_40_radians_per_second():
    box, dt_s = SecondOrder((4, 64, 6400), (80, 6400)), 0.0002
    largest = 0.0
    for i in range(10000):
        value = box.update(sin(40 * i * dt_s), dt_s)
        if i > 5000:
            largest = max(largest, abs(value))
    # Theory at s = 40i: |2560i| / |4800 + 3200i|
    assert largest == pytest.approx(2560 / sqrt(4800**2 + 3200**2), rel=0.01)


@pytest.mark.parametrize("x, y", [(-5, 1), (0, 1), (1, 2), (2, 3), (3, 2), (4, 1), (9, 1)])
def test_schedule(x, y):
    assert Schedule(((0, 1), (2, 3), (4, 1)))(x) == pytest.approx(y)


def test_schedule_of_one_point_is_constant():
    assert Schedule(((3, 7),))(-100) == Schedule(((3, 7),))(100) == 7
