"""Compares our F-16 with results printed in the textbook. This is the main proof.

The textbook uses its own approximate atmosphere and gravity of 32.17 ft/s2, so these tests
use them too: otherwise we would be measuring that difference, not our equations.
"""

import shutil
import tempfile
import tomllib
from functools import cache
from math import atan, atan2, cos, degrees, radians, sin, sqrt
from pathlib import Path

import pytest

from f22sim.contracts import AircraftState
from f22sim.contracts.rotations import body_to_world, quaternion_from_euler
from f22sim.physics.aerodynamics import Surfaces
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.atmosphere import Air
from f22sim.physics.flight_model import AircraftFlightModel

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation"
CASES = tomllib.loads((FOLDER / "published_cases.toml").read_text(encoding="utf-8"))
FOOT = 0.3048
SLUG = 14.593902937
GRAVITY_FTPS2 = 32.17
TRIM_SPEED_FTPS = 502.0
FUEL_KG = 2000.0  # makes the total mass the textbook's


def textbook_air(altitude_m):
    """Subroutine ADC of the textbook."""
    altitude_ft = altitude_m / FOOT
    factor = 1.0 - 0.703e-5 * altitude_ft
    temperature_r = 390.0 if altitude_ft >= 35000.0 else 519.0 * factor
    density = 2.377e-3 * factor**4.14 * SLUG / FOOT**3
    return Air(temperature_r / 1.8, 0.0, density, sqrt(1.4 * 1716.3 * temperature_r) * FOOT)


@cache
def textbook_model(cg_chord_fraction):
    """Our F-16 with another centre of gravity, set in its file as a user would."""
    shipped = "centre_of_gravity_chord_fraction = { value = 0.35,"
    with tempfile.TemporaryDirectory() as temporary:
        folder = shutil.copytree(FOLDER, Path(temporary) / "jet")
        file = folder / "aircraft.toml"
        text = file.read_text(encoding="utf-8")
        assert shipped in text
        file.write_text(
            text.replace(shipped, shipped.replace("0.35", str(cg_chord_fraction))),
            encoding="utf-8",
        )
        data = load_aircraft(folder)
    return AircraftFlightModel(data, textbook_air, GRAVITY_FTPS2 * FOOT)


def textbook_power_percent(throttle):
    """Subroutine TGEAR of the textbook: its throttle includes the afterburner."""
    return 64.94 * throttle if throttle <= 0.77 else 217.38 * throttle - 117.38


def rates_in_textbook_units(case, airspeed_ftps, attitude, rates_radps, altitude_ft, power_percent):
    alpha, beta, speed = case["alpha_rad"], case["beta_rad"], airspeed_ftps * FOOT
    roll, pitch, heading = attitude
    p, q, r = rates_radps
    u, v, w = speed * cos(alpha) * cos(beta), speed * sin(beta), speed * sin(alpha) * cos(beta)
    state = (
        *(0.0, 0.0, -altitude_ft * FOOT),
        *(u, v, w),
        *quaternion_from_euler(roll, pitch, heading),
        *(p, q, r),
        *(power_percent / 50.0, FUEL_KG),
    )
    surfaces = Surfaces(  # contract signs are the opposite of the textbook's
        tail=-radians(case["elevator_deg"]),
        aileron=-radians(case["aileron_deg"]),
        rudder=-radians(case["rudder_deg"]),
    )
    wanted_power = textbook_power_percent(case["throttle"]) / 50.0
    rate = textbook_model(case["cg_chord_fraction"]).state_rates(state, surfaces, wanted_power)

    north, east, down, u_dot, v_dot, w_dot = rate[:6]
    speed_dot = (u * u_dot + v * v_dot + w * w_dot) / speed
    turning = q * sin(roll) + r * cos(roll)
    return {
        "airspeed_ftps2": speed_dot / FOOT,
        "alpha_radps": (u * w_dot - w * u_dot) / (u * u + w * w),
        "beta_radps": (speed * v_dot - v * speed_dot) / (speed**2 * cos(beta)),
        "roll_radps": p + turning * sin(pitch) / cos(pitch),
        "pitch_radps": q * cos(roll) - r * sin(roll),
        "heading_radps": turning / cos(pitch),
        "p_radps2": rate[10],
        "q_radps2": rate[11],
        "r_radps2": rate[12],
        "north_ftps": north / FOOT,
        "east_ftps": east / FOOT,
        "climb_ftps": -down / FOOT,
        "power_percent_ps": rate[13] * 50.0,
    }


def test_state_derivatives_match_the_textbook():
    """Table 3.5-2: 13 numbers covering all six axes, with every control deflected.

    It reads one spot in each table, and with the trims below only about one table entry in
    seven affects the result. test_table_data.py protects the rest.

    Tolerance 0.03%. The largest difference, 0.02% in roll acceleration, comes from the
    textbook rounding its inertia constants to four digits; the rest agree to 0.011%.
    """
    case = CASES["derivatives"]
    actual = rates_in_textbook_units(
        case,
        case["airspeed_ftps"],
        (case["roll_rad"], case["pitch_rad"], case["heading_rad"]),
        case["rates_radps"],
        case["altitude_ft"],
        case["power_percent"],
    )
    assert actual == pytest.approx(case["expected"], rel=3e-4)


@pytest.mark.parametrize("case", CASES["trim"], ids=lambda case: case["name"])
def test_published_steady_flight_is_steady_in_our_model(case):
    """Tables 3.6-2 and 3.6-3: with the published controls, nothing should accelerate.

    Tolerances follow from the published values having only four digits. The last digit of
    the throttle is worth up to 0.04 ft/s2 with afterburner, and 0.001 ft/s2 below it.
    """
    alpha, beta = case["alpha_rad"], case["beta_rad"]
    turn, pull_up = case.get("turn_radps", 0.0), case.get("pull_up_radps", 0.0)
    sideways_g = turn * TRIM_SPEED_FTPS / GRAVITY_FTPS2
    # Bank for a coordinated turn, then the pitch that keeps the height constant.
    roll = atan(sideways_g * cos(beta) / (cos(alpha) - sideways_g * sin(alpha) * sin(beta)))
    pitch = atan2(
        sin(alpha) * cos(beta) * cos(roll) + sin(beta) * sin(roll), cos(alpha) * cos(beta)
    )
    rates = (
        -turn * sin(pitch),
        turn * sin(roll) * cos(pitch) + pull_up,
        turn * cos(roll) * cos(pitch),
    )
    power = textbook_power_percent(case["throttle"])
    actual = rates_in_textbook_units(case, TRIM_SPEED_FTPS, (roll, pitch, 0.0), rates, 0.0, power)

    throttle_digit = 0.04 if case["throttle"] > 0.77 else 0.001
    assert actual["airspeed_ftps2"] == pytest.approx(0.0, abs=throttle_digit)
    assert actual["climb_ftps"] == pytest.approx(0.0, abs=1e-6)
    assert actual["heading_radps"] == pytest.approx(turn, abs=1e-6)
    for name in ("alpha_radps", "beta_radps", "p_radps2", "q_radps2", "r_radps2"):
        assert actual[name] == pytest.approx(0.0, abs=1.5e-4), name


@pytest.mark.parametrize("case", CASES["trim"][:3], ids=lambda case: case["name"])
def test_our_trim_finder_gives_the_published_trim(case):
    """Table 3.6-3, to within one unit in the last printed digit (elevator: two)."""
    model = textbook_model(case["cg_chord_fraction"])
    speed = TRIM_SPEED_FTPS * FOOT
    trimmed = model.trim(
        AircraftState((0.0, 0.0, 0.0), (speed, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), fuel_kg=FUEL_KG)
    )
    u, _, w = trimmed.velocity_body_mps
    assert atan2(w, u) == pytest.approx(case["alpha_rad"], abs=1e-5)
    assert trimmed.engine_power[0] * 50 / 64.94 == pytest.approx(case["throttle"], abs=1e-4)
    elevator_deg = -degrees(trimmed.controls.tail_symmetric_rad)
    assert elevator_deg == pytest.approx(case["elevator_deg"], abs=2e-3)
    assert body_to_world(trimmed.attitude, trimmed.velocity_body_mps)[2] == pytest.approx(0)
