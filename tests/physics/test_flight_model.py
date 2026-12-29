"""The whole F-16 model, through the same three functions the simulator uses."""

import random
from dataclasses import replace
from math import cos, degrees, hypot, isfinite, pi, radians, sin
from pathlib import Path

import pytest

from f22sim.contracts import AircraftState, ConfigError, ControlOutputs, FlightWarning
from f22sim.contracts.rotations import (
    body_to_world,
    euler_from_quaternion,
    normalise,
    quaternion_from_euler,
)
from f22sim.physics import create_flight_model

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation"
DT = 1 / 120


def wanted(altitude_m=3000.0, airspeed_mps=200.0, heading_rad=0.0, fuel_kg=2000.0):
    return AircraftState(
        position_ned_m=(0.0, 0.0, -altitude_m),
        velocity_body_mps=(airspeed_mps, 0.0, 0.0),
        attitude=quaternion_from_euler(0.0, 0.0, heading_rad),
        fuel_kg=fuel_kg,
    )


@pytest.fixture
def model():
    return create_flight_model(FOLDER)


@pytest.fixture
def trimmed(model):
    return model.trim(wanted())


def fly(model, controls, seconds, dt_s=DT):
    for _ in range(round(seconds / dt_s)):
        snapshot = model.step(controls, dt_s)
    return snapshot


def all_numbers(snapshot):
    state = snapshot.state
    return (
        *state.position_ned_m,
        *state.velocity_body_mps,
        *state.attitude,
        *state.rates_body_radps,
        *state.engine_power,
        state.fuel_kg,
        snapshot.airspeed_mps,
        snapshot.mach,
        snapshot.dynamic_pressure_pa,
        snapshot.alpha_rad,
        snapshot.beta_rad,
        snapshot.load_factor_g,
        snapshot.climb_rate_mps,
        state.controls.tail_symmetric_rad,
        state.controls.aileron_rad,
        state.controls.rudder_rad,
    )


# --- Trim ---


@pytest.mark.parametrize(
    ("altitude_m", "airspeed_mps", "seconds"),
    [
        (0, 100, 10),
        (3000, 90, 10),
        (3000, 200, 10),
        (9000, 250, 10),
        (12000, 280, 10),
        (15000, 280, 10),
        (0, 300, 4),
    ],
)
def test_trimmed_flight_stays_level(model, altitude_m, airspeed_mps, seconds):
    """Without touching the controls. The bare aircraft is unstable in pitch: tiny errors grow,
    doubling every 6 s at 200 m/s but every 0.7 s at 300 m/s at sea level. So without a
    flight computer it cannot be expected to hold much longer than this."""
    trimmed = model.trim(wanted(altitude_m, airspeed_mps, heading_rad=1.0))
    first = model.reset(trimmed)
    assert first.load_factor_g == pytest.approx(1.0, abs=1e-9)
    assert first.climb_rate_mps == pytest.approx(0.0, abs=1e-9)
    assert first.airspeed_mps == pytest.approx(airspeed_mps)
    last = fly(model, trimmed.controls, seconds)
    assert last.altitude_m == pytest.approx(altitude_m, abs=2.0)
    assert last.airspeed_mps == pytest.approx(airspeed_mps, abs=0.5)
    roll, _, heading = euler_from_quaternion(last.state.attitude)
    assert roll == pytest.approx(0.0, abs=radians(0.5))
    assert heading == pytest.approx(1.0, abs=radians(0.5))


def test_trim_keeps_what_was_asked_and_leaves_the_flight_alone(model):
    before = model.reset(model.trim(wanted()))
    asked = wanted(5000, 180, heading_rad=-2.0, fuel_kg=1500)
    trimmed = model.trim(asked)
    assert trimmed.position_ned_m == asked.position_ned_m
    assert trimmed.fuel_kg == 1500
    assert hypot(*trimmed.velocity_body_mps) == pytest.approx(180)
    assert euler_from_quaternion(trimmed.attitude)[2] == pytest.approx(-2.0)
    assert trimmed.engine_power == pytest.approx(trimmed.controls.throttle)
    after = model.step(before.state.controls, DT)
    assert (after.step, after.altitude_m) == (1, pytest.approx(3000, abs=0.01))


@pytest.mark.parametrize(
    ("altitude_m", "airspeed_mps", "reason"),
    [
        (3000, 60, "too slow"),
        (3000, 0, "too slow"),
        (0, 450, "kN of thrust"),
        (19000, 160, "too slow"),
    ],
)
def test_impossible_trim_is_explained(model, altitude_m, airspeed_mps, reason):
    with pytest.raises(ConfigError, match=reason) as problem:
        model.trim(wanted(altitude_m, airspeed_mps))
    assert "airspeed_mps" in str(problem.value)
    assert "sim.toml" in str(problem.value)


@pytest.mark.parametrize("fuel_kg", [0.0, -5.0])
def test_trim_without_fuel_names_the_setting(model, fuel_kg):
    with pytest.raises(ConfigError, match="fuel_kg under .start. in sim.toml"):
        model.trim(wanted(fuel_kg=fuel_kg))


# --- Directions: contracts say positive deflection gives a positive moment ---


@pytest.mark.parametrize(
    ("control", "axis"), [("tail_symmetric_rad", 1), ("aileron_rad", 0), ("rudder_rad", 2)]
)
@pytest.mark.parametrize("direction", [1, -1])
def test_each_control_turns_the_aircraft_the_right_way(model, trimmed, control, axis, direction):
    model.reset(trimmed)
    neutral = getattr(trimmed.controls, control)
    controls = replace(trimmed.controls, **{control: neutral + direction * radians(2)})
    snapshot = fly(model, controls, 0.3)
    rates = snapshot.state.rates_body_radps
    assert direction * rates[axis] > radians(1)
    if control != "rudder_rad":  # rudder also rolls the F-16 strongly the other way
        assert max(rates, key=abs) == rates[axis]
    attitude_change = euler_from_quaternion(snapshot.state.attitude)[axis]
    if axis == 1:
        attitude_change -= euler_from_quaternion(trimmed.attitude)[1]
    assert direction * attitude_change > 0


def test_pulling_up_climbs_and_raises_load_factor(model, trimmed):
    model.reset(trimmed)
    controls = replace(
        trimmed.controls, tail_symmetric_rad=trimmed.controls.tail_symmetric_rad + radians(1)
    )
    snapshot = fly(model, controls, 1.5)
    assert snapshot.load_factor_g > 1.5
    assert snapshot.alpha_rad > radians(2)
    assert snapshot.climb_rate_mps > 1


def test_sideslip_signs(model):
    """Moving to the right: beta is positive, air pushes left, and the nose swings right."""
    start = replace(wanted(), velocity_body_mps=(200.0, 20.0, 5.0))
    assert model.reset(start).beta_rad > 0
    snapshot = model.step(ControlOutputs(), DT)
    assert snapshot.state.rates_body_radps[2] > 0
    assert snapshot.state.rates_body_radps[0] < 0  # and it rolls away from the wind
    assert snapshot.state.velocity_body_mps[1] < 20.0


def test_more_throttle_accelerates(model, trimmed):
    model.reset(trimmed)
    snapshot = fly(model, replace(trimmed.controls, throttle=(1.0, 1.0), afterburner=True), 5)
    assert snapshot.airspeed_mps > 205
    assert snapshot.state.engine_power[0] > 1


# --- Engine mapping, fuel and controls the F-16 lacks ---


def test_one_engine_uses_the_average_throttle(model, trimmed):
    model.reset(trimmed)
    split = fly(model, replace(trimmed.controls, throttle=(0.8, 0.2)), 1)
    model.reset(trimmed)
    even = fly(model, replace(trimmed.controls, throttle=(0.5, 0.5)), 1)
    assert split == even
    assert split.state.engine_power[0] == split.state.engine_power[1]


def test_each_throttle_is_limited_before_averaging(model, trimmed):
    model.reset(trimmed)
    snapshot = fly(model, replace(trimmed.controls, throttle=(2.0, 0.0), afterburner=True), 8)
    assert snapshot.state.controls.throttle == (0.5, 0.5)
    assert snapshot.state.engine_power[0] == pytest.approx(0.5, abs=0.01)


def test_afterburner_is_reported_only_while_it_burns(model, trimmed):
    def burning(controls, seconds):
        return fly(model, controls, seconds).state.controls.afterburner

    full = replace(trimmed.controls, throttle=(1.0, 1.0), afterburner=True)
    model.reset(trimmed)
    assert not burning(replace(full, throttle=(0.9, 0.9)), 8)  # not at full throttle
    model.reset(trimmed)
    assert not burning(full, 0.1)  # still spinning up
    assert burning(full, 10)
    assert not burning(replace(full, afterburner=False), DT)
    model.reset(replace(trimmed, fuel_kg=0.0, engine_power=(2.0, 2.0)))
    assert not burning(full, DT)


def test_reported_surfaces_are_the_actual_not_the_requested_ones(model, trimmed):
    model.reset(trimmed)
    start = trimmed.controls
    request = replace(start, tail_symmetric_rad=1.0, aileron_rad=1.0, rudder_rad=1.0)
    first = model.step(request, DT).state.controls
    assert first.tail_symmetric_rad - start.tail_symmetric_rad == pytest.approx(radians(60) * DT)
    assert first.aileron_rad == pytest.approx(radians(80) * DT)
    assert first.rudder_rad == pytest.approx(radians(120) * DT)
    last = fly(model, request, 1).state.controls
    assert last.tail_symmetric_rad == pytest.approx(radians(25), abs=1e-6)
    assert last.aileron_rad == pytest.approx(radians(21.5), abs=1e-6)
    assert last.rudder_rad == pytest.approx(radians(30), abs=1e-6)


def test_controls_the_f16_lacks_have_no_effect_and_read_zero(model, trimmed):
    model.reset(trimmed)
    plain = fly(model, trimmed.controls, 0.5)
    model.reset(trimmed)
    extra = replace(
        trimmed.controls, tail_differential_rad=0.2, flaperon_rad=0.2, nozzle_pitch_rad=0.2
    )
    assert fly(model, extra, 0.5) == plain


def test_burning_fuel_makes_the_aircraft_lighter(model, trimmed):
    model.reset(trimmed)
    after = fly(model, trimmed.controls, 5)
    burnt = 2000 - after.state.fuel_kg
    assert 0.5 < burnt < 5
    full, empty = model.trim(wanted(fuel_kg=3000)), model.trim(wanted(fuel_kg=500))
    assert empty.velocity_body_mps[2] < full.velocity_body_mps[2]  # needs less lift


def test_empty_tank_stops_the_engine_but_not_the_flight(model):
    trimmed = model.trim(wanted(fuel_kg=0.2))
    model.reset(trimmed)
    snapshot = fly(model, trimmed.controls, 8)
    assert snapshot.state.fuel_kg == 0.0
    assert snapshot.state.engine_power[0] < 0.05
    assert snapshot.airspeed_mps < 200
    assert FlightWarning.LOW_FUEL in snapshot.warnings


def test_an_engine_without_fuel_gives_no_thrust_even_while_still_turning(model, trimmed):
    def speed_after_one_step(power, fuel_kg):
        model.reset(replace(trimmed, engine_power=(power, power), fuel_kg=fuel_kg))
        return model.step(trimmed.controls, DT).airspeed_mps

    assert speed_after_one_step(2.0, 0.0) == speed_after_one_step(0.0, 0.0) < 200.0
    assert speed_after_one_step(2.0, 1.0) > 200.0


# --- Warnings ---


def test_warnings_follow_the_thresholds_in_the_aircraft_file(model, trimmed):
    def warnings(state):
        return model.reset(state).warnings

    def at_alpha(degrees_, speed=100.0):
        angle = radians(degrees_)
        return replace(trimmed, velocity_body_mps=(speed * cos(angle), 0.0, speed * sin(angle)))

    assert warnings(trimmed) == frozenset()
    assert FlightWarning.STALL not in warnings(at_alpha(24))
    assert FlightWarning.STALL in warnings(at_alpha(26))
    assert FlightWarning.OVER_G in warnings(at_alpha(20, speed=350.0))
    assert FlightWarning.OVER_G in warnings(at_alpha(-10, speed=350.0))
    assert warnings(replace(trimmed, fuel_kg=449.0)) == {FlightWarning.LOW_FUEL}
    low = replace(trimmed, position_ned_m=(0.0, 0.0, -149.0))
    assert warnings(low) == {FlightWarning.GROUND_PROXIMITY}
    diving = replace(trimmed, attitude=quaternion_from_euler(0.0, -pi / 2, 0.0))
    assert FlightWarning.GROUND_PROXIMITY not in warnings(diving)
    diving = replace(diving, position_ned_m=(0.0, 0.0, -1500.0))
    assert FlightWarning.GROUND_PROXIMITY in warnings(diving)


# --- Extremes ---


@pytest.mark.parametrize(
    ("velocity", "attitude"),
    [
        ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),  # standing still in the air
        ((200.0, 0.0, 0.0), (0.0, pi / 2, 0.0)),  # straight up
        ((200.0, 0.0, 0.0), (0.0, -pi / 2, 0.0)),  # straight down
        ((-150.0, 0.0, 0.0), (0.0, 0.0, 0.0)),  # backwards
        ((0.0, 0.0, 120.0), (0.0, 0.0, 0.0)),  # falling flat
        ((0.0, 150.0, 0.0), (1.0, 0.0, 0.0)),  # sideways
        ((900.0, 0.0, 0.0), (pi, 0.0, 0.0)),  # far too fast, inverted
    ],
)
def test_strange_situations_give_finite_results(model, velocity, attitude):
    start = replace(wanted(), velocity_body_mps=velocity, attitude=quaternion_from_euler(*attitude))
    assert all(map(isfinite, all_numbers(model.reset(start))))
    for _ in range(120 * 20):
        assert all(map(isfinite, all_numbers(model.step(ControlOutputs(), DT))))


def test_random_tumbling_never_breaks_the_model(model):
    chance = random.Random(22)
    for _ in range(5):
        model.reset(
            AircraftState(
                position_ned_m=(0.0, 0.0, -chance.uniform(0, 25000)),
                velocity_body_mps=tuple(chance.uniform(-300, 300) for _ in range(3)),
                attitude=normalise(tuple(chance.gauss(0, 1) for _ in range(4))),
                rates_body_radps=tuple(chance.uniform(-4, 4) for _ in range(3)),
                fuel_kg=500.0,
                engine_power=(1.0, 1.0),
            )
        )
        for step in range(120 * 30):
            if step % 60 == 0:
                angles = [chance.uniform(-2, 2) for _ in range(6)]
                throttle = (chance.uniform(-1, 2), 1.0)
                controls = ControlOutputs(*angles, throttle, chance.random() < 0.5)
            snapshot = model.step(controls, DT)
            assert all(map(isfinite, all_numbers(snapshot)))
            assert max(map(abs, snapshot.state.rates_body_radps)) < 30
            assert snapshot.airspeed_mps < 700


def test_it_does_not_keep_flying_backwards(model):
    """Regression: with edge values simply held, it flew steadily tail first."""
    model.reset(replace(wanted(9000), velocity_body_mps=(-150.0, 0.0, 5.0)))
    angles = [degrees(fly(model, ControlOutputs(), 1).alpha_rad) for _ in range(20)]
    assert max(map(abs, angles[-10:])) < 90


def test_below_sea_level_it_flies_on_in_sea_level_air(model):
    trimmed = model.trim(wanted(altitude_m=0.0, airspeed_mps=150.0))
    model.reset(replace(trimmed, position_ned_m=(0.0, 0.0, 200.0)))
    snapshot = fly(model, trimmed.controls, 2)
    assert snapshot.altitude_m == pytest.approx(-200, abs=0.5)
    assert snapshot.height_above_ground_m == snapshot.altitude_m
    assert not snapshot.on_ground and not snapshot.crashed


# --- Contract details ---


def test_snapshot_describes_the_state(model, trimmed):
    model.reset(trimmed)
    snapshot = fly(model, trimmed.controls, 1)
    assert snapshot.step == 120
    assert snapshot.time_s == pytest.approx(1.0)
    velocity = body_to_world(snapshot.state.attitude, snapshot.state.velocity_body_mps)
    assert snapshot.climb_rate_mps == pytest.approx(-velocity[2])
    assert snapshot.state.position_ned_m[0] == pytest.approx(200.0, abs=0.1)
    # 3000 m standard air: 0.90912 kg/m3 and 328.58 m/s.
    assert snapshot.dynamic_pressure_pa == pytest.approx(0.5 * 0.90912 * 200**2, rel=1e-3)
    assert snapshot.mach == pytest.approx(200 / 328.58, rel=1e-3)
    assert hypot(*snapshot.state.attitude) == pytest.approx(1.0, abs=1e-12)


def test_reset_starts_from_exactly_the_given_state(model, trimmed):
    model.reset(trimmed)
    fly(model, ControlOutputs(aileron_rad=0.1), 1)
    snapshot = model.reset(trimmed)
    assert snapshot.state == trimmed
    assert (snapshot.time_s, snapshot.step) == (0.0, 0)


def test_step_needs_reset_first(model):
    with pytest.raises(RuntimeError, match="reset"):
        model.step(ControlOutputs(), DT)


def test_the_same_inputs_give_exactly_the_same_flight(trimmed):
    def flight():
        model = create_flight_model(FOLDER)
        model.reset(trimmed)
        chance = random.Random(5)
        return [
            model.step(ControlOutputs(*(chance.uniform(-0.2, 0.2) for _ in range(6))), DT)
            for _ in range(600)
        ]

    assert flight() == flight()


def test_flight_converges_as_the_step_shrinks(model, trimmed):
    """With the surfaces still, halving the step should cut the error by about 16."""
    rolling = replace(trimmed, rates_body_radps=(0.6, 0.05, 0.0))

    def end(dt_s):
        model.reset(rolling)
        return fly(model, trimmed.controls, 2, dt_s).state.position_ned_m

    exact = end(1 / 960)

    def error(dt_s):
        return hypot(*(a - b for a, b in zip(end(dt_s), exact, strict=True)))

    assert error(1 / 120) < 1e-3
    assert error(1 / 60) < error(1 / 15) / 16
