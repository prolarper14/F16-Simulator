from math import radians
from pathlib import Path

import pytest

from f22sim.physics.actuators import Actuator
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.engine import (
    commanded_power,
    power_for_thrust,
    power_rate,
    thrust_and_fuel_flow,
)

ENGINE = load_aircraft(Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation").engine
POUND_FORCE_N = 4.4482216


def test_thrust_matches_the_si_table_of_nasa_tp_1538():
    """Table VI(a) gives the same data in newtons, so this checks our unit conversion.

    Tolerance 0.01%: NASA used a rounded factor, 0.005% below the exact one.
    """
    for power, altitude_m, mach, expected_n in (
        (0.0, 3048, 0.6, -3158),
        (1.0, 0, 0.2, 56401),
        (1.0, 12192, 0.8, 14456),
        (2.0, 0, 1.0, 128485),
    ):
        thrust_n, _ = thrust_and_fuel_flow(ENGINE, power, altitude_m, mach)
        assert thrust_n == pytest.approx(expected_n, rel=1e-4)


def test_afterburner_needs_full_throttle():
    assert commanded_power(0.5, True) == 0.5
    assert commanded_power(0.99, True) == 0.99
    assert commanded_power(1.0, False) == 1.0
    assert commanded_power(1.0, True) == 2.0
    assert commanded_power(-3.0, False) == 0.0
    assert commanded_power(7.0, False) == 1.0


def test_engine_takes_time_to_spin_up_and_then_settles():
    power, seconds_to_dry = 0.0, None
    for step in range(120 * 30):
        power += power_rate(power, 2.0) / 120
        if seconds_to_dry is None and power >= 1.0:
            seconds_to_dry = step / 120
    assert 2 < seconds_to_dry < 10
    assert power == pytest.approx(2.0, abs=1e-6)
    for _ in range(120 * 30):
        power += power_rate(power, 0.3) / 120
    assert power == pytest.approx(0.3, abs=1e-6)


def test_fuel_flow_rises_with_power_and_is_never_negative():
    for altitude_m in (0, 9000, 18000):
        for mach in (0.0, 0.5, 1.0, 3.0):
            flows = [
                thrust_and_fuel_flow(ENGINE, power, altitude_m, mach)[1]
                for power in (0.0, 0.5, 1.0, 1.5, 2.0)
            ]
            assert flows[0] > 0
            assert flows == sorted(flows)
    # Sea-level dry thrust at 0.75 lb of fuel per pound-force per hour.
    _, flow = thrust_and_fuel_flow(ENGINE, 1.0, 0, 0)
    assert flow == pytest.approx(12680 * 0.75 * 0.45359237 / 3600)
    _, flow = thrust_and_fuel_flow(ENGINE, 2.0, 0, 0)
    assert flow == pytest.approx(20000 * 1.94 * 0.45359237 / 3600)


def test_power_for_thrust_is_the_reverse_of_thrust():
    thrust_n, _ = thrust_and_fuel_flow(ENGINE, 0.37, 4000, 0.55)
    assert power_for_thrust(ENGINE, thrust_n, 4000, 0.55) == pytest.approx(0.37)
    assert power_for_thrust(ENGINE, 30000 * POUND_FORCE_N, 0, 0.5) is None
    assert power_for_thrust(ENGINE, -30000 * POUND_FORCE_N, 0, 0.5) is None


def test_actuator_respects_speed_and_position_limits():
    actuator = Actuator(limit_rad=radians(25), rate_limit_radps=radians(60), lag_s=0.0495)
    position, dt_s = 0.0, 1 / 120
    history = []
    for _ in range(120):
        moved = actuator.move(position, radians(90), dt_s)
        assert moved - position <= radians(60) * dt_s + 1e-12
        position = moved
        history.append(position)
    assert history[-1] == pytest.approx(radians(25), abs=1e-6)
    assert history[23] == pytest.approx(radians(12), rel=1e-6)  # 0.2 s at 60 degrees per second


def test_small_actuator_movements_follow_the_published_lag():
    actuator = Actuator(limit_rad=1.0, rate_limit_radps=1.0, lag_s=0.05)
    position = 0.0
    for _ in range(10):
        position = actuator.move(position, 0.01, 0.005)
    assert position == pytest.approx(0.01 * (1 - 0.36788), rel=1e-4)  # 63% after one lag
