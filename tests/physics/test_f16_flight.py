"""The F-16A flown through the same functions as the simulator, and against published flights."""

import random
from dataclasses import replace
from math import cos, degrees, hypot, isfinite, log, pi, radians, sin, tan
from pathlib import Path

import numpy as np
import pytest

from f22sim.contracts import AircraftState, ControlOutputs
from f22sim.contracts.rotations import (
    body_to_world,
    euler_from_quaternion,
    normalise,
    quaternion_from_euler,
)
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.atmosphere import standard_air
from f22sim.physics.flight_model import AircraftFlightModel

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16"
DATA = load_aircraft(FOLDER)
DT = 1 / 120
POUND_KG = 0.45359237
G = 9.80665


def start(altitude_m=3000.0, airspeed_mps=200.0, fuel_kg=2000.0, weight_lb=None):
    if weight_lb is not None:
        fuel_kg = weight_lb * POUND_KG - DATA.mass_without_fuel_kg
    return AircraftState(
        (0.0, 0.0, -altitude_m), (airspeed_mps, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), fuel_kg=fuel_kg
    )


@pytest.fixture
def model():
    return AircraftFlightModel(DATA)


def fly(model, controls, seconds):
    for _ in range(round(seconds / DT)):
        snapshot = model.step(controls, DT)
    return snapshot


# --- Trim ---


@pytest.mark.parametrize(
    ("altitude_m", "airspeed_mps"), [(0, 100), (3000, 100), (3000, 200), (9000, 250), (12000, 270)]
)
def test_trimmed_flight_stays_level(model, altitude_m, airspeed_mps):
    trimmed = model.trim(start(altitude_m, airspeed_mps))
    first = model.reset(trimmed)
    assert first.load_factor_g == pytest.approx(1.0, abs=1e-9)
    last = fly(model, trimmed.controls, 4)
    assert last.altitude_m == pytest.approx(altitude_m, abs=1.0)
    assert last.airspeed_mps == pytest.approx(airspeed_mps, abs=0.3)
    assert last.state.controls.leading_edge_flap_rad == pytest.approx(
        trimmed.controls.leading_edge_flap_rad
    )
    roll, _, heading = euler_from_quaternion(last.state.attitude)
    assert (roll, heading) == pytest.approx((0.0, 0.0), abs=1e-6)


@pytest.mark.parametrize(("altitude_m", "airspeed_mps"), [(0, 90), (3000, 200), (9000, 280)])
def test_trim_uses_nasas_flap_schedule(model, altitude_m, airspeed_mps):
    snapshot = model.reset(model.trim(start(altitude_m, airspeed_mps)))
    flap_deg = 1.38 * degrees(snapshot.alpha_rad) - 9.05 * 0.7 * snapshot.mach**2 + 1.45
    actual = degrees(snapshot.state.controls.leading_edge_flap_rad)
    assert actual == pytest.approx(min(25.0, max(0.0, flap_deg)), abs=1e-9)


# Level flight of the later VISTA F-16 in its builders' simulation, 24 892.6 lb: D. J. Reynolds,
# AFIT/GE/ENG/93D-34, 1993, table B.1. Mach, altitude ft, angle of attack, elevator (NASA sign).
VISTA = [
    (0.40, 1000, 4.68, -1.976),
    (0.60, 1000, 2.14, -1.834),
    (0.70, 10000, 2.08, -1.773),
    (0.40, 20000, 10.34, -1.010),
    (0.50, 20000, 6.21, -1.584),
    (0.70, 20000, 3.07, -1.759),
    (0.90, 20000, 1.61, -2.636),
    (0.50, 30000, 10.05, -0.960),
    (0.70, 30000, 4.65, -1.744),
    (0.90, 30000, 2.36, -2.596),
    (0.70, 40000, 7.27, -1.125),
    (0.90, 40000, 3.60, -2.629),
]


@pytest.mark.parametrize(("mach", "altitude_ft", "alpha_deg", "elevator_deg"), VISTA)
def test_level_flight_resembles_another_f16_simulation(mach, altitude_ft, alpha_deg, elevator_deg):
    altitude_m = altitude_ft * 0.3048
    speed = mach * standard_air(altitude_m).speed_of_sound_mps
    # Heavier than our F-16A with full tanks, so the difference goes into the aircraft itself.
    data = replace(DATA, mass_without_fuel_kg=24892.6 * POUND_KG - 2000.0)
    model = AircraftFlightModel(data)
    trimmed = model.trim(start(altitude_m, speed, fuel_kg=2000.0))
    assert degrees(model.reset(trimmed).alpha_rad) == pytest.approx(alpha_deg, abs=0.7)
    # A known difference: ours is about 1.3 degrees less nose-up, and 2.1 at Mach 0.9.
    # The other aircraft carries missiles, and may balance elsewhere.
    assert -degrees(trimmed.controls.tail_symmetric_rad) == pytest.approx(elevator_deg, abs=2.2)


# --- Free motion, compared with NASA figure 15 ---


def slow_wind_tunnel_model():
    """NASA's simulation had no Mach effects."""
    effects = DATA.aero.mach_effects
    never = replace(effects, mach=type(effects.mach)([98.0, 99.0]))
    data = replace(DATA, aero=replace(DATA.aero, mach_effects=never))
    return AircraftFlightModel(data)


def level_at_alpha(model, alpha_deg):
    """Level flight at 9144 m and 20 500 lb with this angle of attack.

    Lift grows with speed squared, so alpha is almost a straight line against 1 / speed^2.
    Drawing that line through the last two tries finds the speed in a few steps.
    """

    def error(slowness):
        state = model.trim(start(9144, slowness**-0.5, weight_lb=20500))
        return degrees(model.reset(state).alpha_rad) - alpha_deg, state

    old, new = 200.0**-2, 150.0**-2
    old_error, _ = error(old)
    for _ in range(12):
        new_error, state = error(new)
        if abs(new_error) < 1e-9:
            return state
        old, new = new, new - new_error * (new - old) / (new_error - old_error)
        old_error = new_error
    raise AssertionError(f"found no level flight at {alpha_deg} degrees")


@pytest.mark.parametrize(
    ("alpha_deg", "period_s", "dutch_halvings", "roll_halvings"),
    # Must equal figure_15 in nasa_tp1538_tables.toml.
    [(5, 2.7, 0.34, 2.15), (10, 3.1, 0.37, 1.2), (15, 3.1, 0.36, 0.85)],
)
def test_natural_motions_match_nasa_figure_15(alpha_deg, period_s, dutch_halvings, roll_halvings):
    """Level at 9144 m, controls fixed. Halvings: how often per second a motion halves."""
    model = slow_wind_tunnel_model()
    state = level_at_alpha(model, alpha_deg)

    pitch = radians(alpha_deg)

    def sideways_rates(v, p, r, roll):
        full = replace(
            state,
            velocity_body_mps=(state.velocity_body_mps[0], v, state.velocity_body_mps[2]),
            rates_body_radps=(p, 0.0, r),
            attitude=quaternion_from_euler(roll, pitch, 0.0),
        )
        model.reset(full)
        rates = model.state_rates(model._state, model._surfaces, state.engine_power[0])
        return np.array([rates[4], rates[10], rates[12], p + r * tan(pitch)])

    step = 1e-4
    matrix = np.column_stack(
        [(sideways_rates(*row) - sideways_rates(*-row)) / (2 * step) for row in np.eye(4) * step]
    )
    motions = np.linalg.eigvals(matrix)
    dutch = next(m for m in motions if m.imag > 0.1)
    roll = min(m.real for m in motions if abs(m.imag) < 1e-6)
    assert 2 * pi / dutch.imag == pytest.approx(period_s, abs=0.15)
    assert -dutch.real / log(2) == pytest.approx(dutch_halvings, abs=0.03)
    assert -roll / log(2) == pytest.approx(roll_halvings, rel=0.05)


# --- Controls ---


@pytest.mark.parametrize(("altitude_m", "airspeed_mps"), [(3000, 110), (3000, 200), (9000, 285)])
@pytest.mark.parametrize("direction", [1, -1])
def test_each_control_turns_the_aircraft_the_right_way(model, altitude_m, airspeed_mps, direction):
    trimmed = model.trim(start(altitude_m, airspeed_mps))
    for control, axis in (("tail_symmetric_rad", 1), ("aileron_rad", 0), ("rudder_rad", 2)):
        model.reset(trimmed)
        moved = getattr(trimmed.controls, control) + direction * radians(3)
        snapshot = fly(model, replace(trimmed.controls, **{control: moved}), 0.3)
        assert direction * snapshot.state.rates_body_radps[axis] > radians(0.5), control


def test_tail_halves_follow_the_ailerons(model):
    """NASA's aileron tables include them, so a separate request must not count twice."""
    trimmed = model.trim(start())
    model.reset(trimmed)
    plain = fly(model, replace(trimmed.controls, aileron_rad=0.1), 0.5)
    assert plain.state.controls.tail_differential_rad == pytest.approx(0.1 * 5.375 / 21.5, rel=1e-3)
    model.reset(trimmed)
    extra = replace(trimmed.controls, aileron_rad=0.1, tail_differential_rad=0.09)
    assert fly(model, extra, 0.5) == plain


def test_flap_and_speed_brake_move_at_their_own_speed_and_stop_at_their_limits(model):
    trimmed = model.trim(start())
    model.reset(trimmed)
    request = replace(trimmed.controls, leading_edge_flap_rad=2.0, speedbrake_rad=2.0)
    first = model.step(request, DT).state.controls
    moved = first.leading_edge_flap_rad - trimmed.controls.leading_edge_flap_rad
    assert moved == pytest.approx(radians(25) * DT)
    assert first.speedbrake_rad == pytest.approx(radians(30) * DT)
    last = fly(model, request, 3).state.controls
    assert degrees(last.leading_edge_flap_rad) == pytest.approx(25, abs=1e-3)
    assert degrees(last.speedbrake_rad) == pytest.approx(60, abs=1e-3)
    closed = fly(model, replace(request, leading_edge_flap_rad=-1, speedbrake_rad=-1), 4)
    assert closed.state.controls.leading_edge_flap_rad == pytest.approx(0, abs=1e-4)
    assert closed.state.controls.speedbrake_rad == pytest.approx(0, abs=1e-4)


def test_speed_brake_slows_the_aircraft(model):
    trimmed = model.trim(start())
    model.reset(trimmed)
    without = fly(model, trimmed.controls, 2).airspeed_mps
    model.reset(trimmed)
    assert fly(model, replace(trimmed.controls, speedbrake_rad=1.0), 2).airspeed_mps < without - 1


# --- Accelerometer ---


def test_accelerometer_in_level_flight_feels_only_the_support_of_the_air(model):
    snapshot = model.reset(model.trim(start(3000, 110)))
    alpha = snapshot.alpha_rad
    assert snapshot.accelerometer_body_g == pytest.approx((sin(alpha), 0.0, -cos(alpha)), abs=1e-9)


def test_accelerometer_equals_acceleration_minus_gravity(model):
    trimmed = model.trim(start())
    model.reset(trimmed)
    controls = replace(trimmed.controls, tail_symmetric_rad=0.05, rudder_rad=0.1, aileron_rad=0.03)
    fly(model, controls, 1)
    rates = model.state_rates(model._state, model._surfaces, model._state[13])
    snapshot = model.step(controls, 1e-7)
    u, v, w = snapshot.state.velocity_body_mps
    p, q, r = snapshot.state.rates_body_radps
    turning = (q * w - r * v, r * u - p * w, p * v - q * u)
    down = [
        body_to_world(snapshot.state.attitude, axis)[2]
        for axis in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    ]
    for i in range(3):
        felt = (rates[3 + i] + turning[i]) / G - down[i]
        assert snapshot.accelerometer_body_g[i] == pytest.approx(felt, abs=1e-4)


# --- Extremes ---


def test_deep_stall_holds_the_aircraft_although_the_tail_pushes_the_nose_down():
    """Nothing is scripted: this follows from NASA's tables. Real F-16s do this too."""
    model = slow_wind_tunnel_model()
    angle, speed = radians(60), 85.0
    model.reset(
        replace(
            start(12000, 85),
            velocity_body_mps=(speed * cos(angle), 0.0, speed * sin(angle)),
            attitude=quaternion_from_euler(0.0, radians(-20), 0.0),
            controls=ControlOutputs(tail_symmetric_rad=radians(-25), leading_edge_flap_rad=1.0),
        )
    )
    controls = ControlOutputs(tail_symmetric_rad=radians(-25), leading_edge_flap_rad=1.0)
    alphas = [degrees(fly(model, controls, 1).alpha_rad) for _ in range(20)]
    assert all(35 < alpha < 85 for alpha in alphas), alphas


def test_random_tumbling_never_breaks_the_model(model):
    chance = random.Random(16)
    for _ in range(6):
        model.reset(
            AircraftState(
                position_ned_m=(0.0, 0.0, -chance.uniform(0, 20000)),
                velocity_body_mps=tuple(chance.uniform(-450, 450) for _ in range(3)),
                attitude=normalise(tuple(chance.gauss(0, 1) for _ in range(4))),
                rates_body_radps=tuple(chance.uniform(-4, 4) for _ in range(3)),
                fuel_kg=500.0,
                engine_power=(1.0, 1.0),
            )
        )
        for step in range(120 * 20):
            if step % 60 == 0:
                angles = [chance.uniform(-2, 2) for _ in range(8)]
                controls = ControlOutputs(*angles, (chance.uniform(-1, 2), 1.0), step % 7 < 3)
            snapshot = model.step(controls, DT)
            state = snapshot.state
            numbers = (*state.position_ned_m, *state.velocity_body_mps, *state.rates_body_radps)
            assert all(map(isfinite, (*numbers, *snapshot.accelerometer_body_g)))
            assert max(map(abs, state.rates_body_radps)) < 30
            assert snapshot.airspeed_mps < 900


def test_without_thrust_the_aircraft_only_loses_energy(model):
    """Height plus speed energy, plus rotation, must fall at every moment while gliding."""
    trimmed = model.trim(start(9000, 220, fuel_kg=2000))
    model.reset(replace(trimmed, fuel_kg=0.0, engine_power=(0.0, 0.0)))
    chance = random.Random(4)
    previous = None
    for step in range(120 * 40):
        if step % 90 == 0:
            controls = replace(
                trimmed.controls,
                tail_symmetric_rad=chance.uniform(-0.05, 0.1),
                aileron_rad=chance.uniform(-0.1, 0.1),
                rudder_rad=chance.uniform(-0.1, 0.1),
            )
        snapshot = model.step(controls, DT)
        energy = snapshot.airspeed_mps**2 / 2 + G * snapshot.altitude_m
        if previous is not None:
            assert energy < previous + 0.02
        previous = energy
    assert hypot(*snapshot.state.attitude) == pytest.approx(1.0, abs=1e-9)
