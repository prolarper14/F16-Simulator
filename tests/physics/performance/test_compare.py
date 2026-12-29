"""Checks the measuring tool itself. How well the aircraft performs is in PERFORMANCE.md."""

import importlib.util
import sys
from dataclasses import replace
from math import atan2, cos, hypot, inf, radians, sin
from pathlib import Path
from types import SimpleNamespace

import pytest

from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.engine import thrust_and_fuel_flow

AIRCRAFT = Path(__file__).parents[3] / "config" / "aircraft"
KG = 9000.0
G = 9.80665


@pytest.fixture(scope="module")
def compare():
    path = Path(__file__).with_name("compare.py")
    spec = importlib.util.spec_from_file_location("compare", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules["compare"] = module  # dataclasses need to find it
    spec.loader.exec_module(module)
    yield module
    del sys.modules["compare"]


@pytest.fixture(scope="module", params=["f16", "f16_validation"])
def pair(request, compare):
    folder = AIRCRAFT / request.param
    return compare.Tunnel(folder), load_aircraft(folder)


def test_weighing_finds_the_mass_in_the_file(pair):
    tunnel, data = pair
    assert tunnel.dry_mass_kg == pytest.approx(data.mass_without_fuel_kg, rel=1e-5)
    assert tunnel.tail_limit_rad == pytest.approx(data.tail.limit_rad, abs=1e-6)


@pytest.mark.parametrize("power", [0.0, 0.5, 1.0, 2.0])
def test_measured_thrust_and_fuel_are_those_of_the_engine(pair, power):
    tunnel, data = pair
    thrust_n, flow = tunnel.thrust(20000, 0.8, power)
    expected_n, expected_flow = thrust_and_fuel_flow(data.engine, power, 6096.0, 0.8)
    assert thrust_n == pytest.approx(expected_n, abs=2.0)
    assert flow == pytest.approx(expected_flow, rel=1e-3)


def test_basic_facts_of_flight(pair, compare):
    tunnel, _ = pair
    polar = tunnel.polar(15000, 0.6)
    assert list(polar.lift_n) == sorted(polar.lift_n)
    assert min(polar.drag_n) > 0
    dry, burning = compare.DRY, compare.AFTERBURNER
    assert tunnel.climb_mps(0, 0.8, KG, burning) > tunnel.climb_mps(0, 0.8, KG, dry) > 0
    assert tunnel.climb_mps(0, 0.8, KG, dry) > tunnel.climb_mps(30000, 0.8, KG, dry)
    held = tunnel.turn_degps(15000, 0.7, KG, burning)
    assert 0 < held < tunnel.turn_degps(15000, 0.7, KG, burning, sustained=False)
    assert tunnel.minimum_speed_mps(0, KG) < tunnel.minimum_speed_mps(0, 1.3 * KG)
    # Too slow to fly at all
    assert tunnel.load_factor_g(30000, 0.15, KG, burning, False) == 0.0


def test_the_flap_schedule_is_the_published_one(compare):
    assert compare.leading_edge_flap_rad(radians(10), 0.0) == pytest.approx(radians(15.25))
    assert compare.leading_edge_flap_rad(radians(30), 0.2) == pytest.approx(radians(25))
    assert compare.leading_edge_flap_rad(radians(0), 0.9) == 0.0


# --- The arithmetic, against cases worked out by hand ---


class SimpleModel:
    """8000 kg without fuel. Lift 500 000 N per radian, drag 5000 N plus a tenth of the lift,
    40 000 N of thrust and 2 kg/s of fuel per unit of power."""

    def reset(self, state):
        self.state = state
        return SimpleNamespace(state=state, mach=hypot(*state.velocity_body_mps) / 300)

    def step(self, controls, dt):
        state, (u, _, w) = self.state, self.state.velocity_body_mps
        alpha, power, mass = atan2(w, u), state.engine_power[0], 8000 + state.fuel_kg
        lift = 500_000 * alpha
        drag = 5000 + 0.1 * abs(lift)
        if u == 0:
            lift = drag = 0
        forward = (40_000 * power - drag * cos(alpha) + lift * sin(alpha)) / mass
        down = (-drag * sin(alpha) - lift * cos(alpha)) / mass + G
        tail = max(-0.4, min(0.4, controls.tail_symmetric_rad))
        self.state = replace(
            state,
            velocity_body_mps=(u + forward * dt, 0.0, w + down * dt),
            rates_body_radps=(0.0, (tail - alpha / 2) * dt, 0.0),
            fuel_kg=state.fuel_kg - 2 * power * dt,
            controls=replace(controls, tail_symmetric_rad=tail),
        )
        return SimpleNamespace(state=self.state)


def test_lift_drag_and_thrust_are_measured_correctly(compare, monkeypatch):
    monkeypatch.setattr(compare, "create_flight_model", lambda folder: SimpleModel())
    tunnel = compare.Tunnel(Path())
    assert tunnel.dry_mass_kg == pytest.approx(8000, rel=1e-5)
    assert tunnel.speed_of_sound(0) == pytest.approx(300)
    drag, alpha = tunnel.polar(0, 0.5).at_lift(100_000)
    assert drag == pytest.approx(15_000, rel=1e-3)
    assert alpha == pytest.approx(0.2, rel=1e-3)
    assert tunnel.thrust(0, 0.5, 1.5) == pytest.approx((60_000, 3), rel=1e-3)


WEIGHT_N = 10_000 * G


@pytest.fixture
def made_up(compare):
    """Builds a tunnel for 10 000 kg from chosen numbers. Sound travels at 300 m/s."""

    def build(thrust, drag_per_lift=0.0, drag=lambda mach: 0.0, alpha=0.0, most_g=20):
        class MadeUp(compare.Tunnel):
            def __init__(self):
                pass

            def speed_of_sound(self, altitude_ft):
                return 300.0

            def thrust(self, altitude_ft, mach, power):
                return thrust(altitude_ft, power), power

            def polar(self, altitude_ft, mach):
                lift = most_g * WEIGHT_N
                return compare.Polar(
                    (0.0, lift), (drag(mach), drag(mach) + drag_per_lift * lift), (alpha, alpha)
                )

        return MadeUp()

    return build


def test_climb_and_acceleration_by_hand(made_up):
    # 60 000 N of thrust against 20 000 N of drag at 150 m/s
    tunnel = made_up(lambda ft, power: 60_000, drag=lambda mach: 20_000)
    assert tunnel.climb_mps(0, 0.5, 10_000, 1) == pytest.approx(40_000 * 150 / 98_066.5)
    assert tunnel.acceleration_mps2(0, 0.5, 10_000, 1) == pytest.approx(4)
    # From 150 to 210 m/s at 4 m/s2
    assert tunnel.seconds_to_accelerate(0, 0.5, 0.7, 10_000, 1) == pytest.approx(15)


def test_thrust_along_a_raised_nose_carries_part_of_the_weight(made_up):
    # Nose 30 degrees up, 50 000 N: 25 000 N upwards, so the wing lifts 73 066.5 N at a drag of
    # 7306.65 N, and 43 301.27 N forwards.
    tunnel = made_up(lambda ft, power: 50_000, drag_per_lift=0.1, alpha=radians(30))
    assert tunnel.spare_force(0, 0.5, 10_000, 1) == pytest.approx(43_301.27 - 7306.65)


def test_turns_by_hand(made_up):
    # Drag is a fifth of lift, and thrust equals the drag at 2 g. The wing gives up at 3 g.
    tunnel = made_up(lambda ft, power: 0.4 * WEIGHT_N, drag_per_lift=0.2, most_g=3)
    assert tunnel.load_factor_g(0, 0.5, 10_000, 2, True) == pytest.approx(2, abs=1e-3)
    # 9.80665 x sqrt(2 x 2 - 1) / 150 m/s = 0.11324 radians per second
    assert tunnel.turn_degps(0, 0.5, 10_000, 2) == pytest.approx(6.488, abs=0.01)
    # 9.80665 x sqrt(3 x 3 - 1) / 150
    assert tunnel.turn_degps(0, 0.5, 10_000, 2, False) == pytest.approx(10.595, abs=0.01)


def test_glide_and_cruise_by_hand(made_up):
    # Drag is a fifth of lift: 5 m forward for each metre down. 19 613 N holds the speed.
    tunnel = made_up(lambda ft, power: 39_226.6 * power, drag_per_lift=0.2)
    assert tunnel.glide(0, 10_000, [0.5])[0] == pytest.approx(5)
    assert tunnel.cruise_flow_kgps(0, 0.5, 10_000) == pytest.approx(0.5, abs=1e-3)


def test_ceiling_by_hand(made_up, compare):
    # Spare force falls by 1 N per foot to zero at 60 000 ft. Climbing 100 ft/min (0.508 m/s) at
    # 150 m/s takes 0.508 x 98 066.5 / 150 = 332 N.
    tunnel = made_up(lambda ft, power: 60_000 - ft)
    assert tunnel.service_ceiling_ft(10_000, 2, [0.5]) == pytest.approx(59_668, abs=100)
    strong, weak = made_up(lambda ft, power: 9e4), made_up(lambda ft, power: 0)
    assert strong.service_ceiling_ft(10_000, 2, [0.5]) == compare.TOP_FT
    assert weak.service_ceiling_ft(10_000, 2, [0.5]) is None


def test_a_speed_beyond_the_drag_peak_is_not_called_reachable(made_up, compare):
    def drag(mach):
        """50 000 N, with a peak of 70 000 N from Mach 0.93 to 1.32, and a wall at 1.71."""
        return 70_000 if 0.93 < mach < 1.32 or mach > 1.71 else 50_000

    top = made_up(lambda ft, power: 60_000, drag=drag).top_speed(0, 10_000, 2)
    assert top.reachable == pytest.approx(0.93, abs=2e-3)
    assert top.held == pytest.approx(1.71, abs=2e-3)
    top = made_up(lambda ft, power: 80_000, drag=drag).top_speed(0, 10_000, 2)
    assert top.reachable == top.held == compare.MACHS[-1]
    assert "limit" in compare._mach(top.held)
    fast_only = made_up(lambda ft, power: 60_000, drag=lambda mach: 9e4 if mach < 1.2 else 0)
    top = fast_only.top_speed(0, 10_000, 2)
    assert (top.reachable, top.held) == (None, compare.MACHS[-1])
    top = made_up(lambda ft, power: 0, drag=drag).top_speed(0, 10_000, 2)
    assert (top.reachable, top.held) == (None, None)


def test_results_at_the_edge_of_a_search_are_marked(compare):
    first, middle, last = compare.MACHS[0], compare.MACHS[5], compare.MACHS[-1]
    assert "limit" in compare._at_mach("1", first)
    assert "limit" not in compare._at_mach("1", middle)
    assert "limit" in compare._at_mach("1", last)
    assert compare._mach(None) == "cannot"


def test_a_wing_that_cannot_lift_the_weight(made_up):
    tunnel = made_up(lambda ft, power: 0, most_g=0.5)
    assert tunnel.spare_force(0, 0.5, 10_000, 1) == -inf
    assert tunnel.minimum_speed_mps(0, 10_000) is None
