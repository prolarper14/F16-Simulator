import random
import shutil
from dataclasses import replace
from math import isfinite
from pathlib import Path

import pytest

from f22sim.contracts import AircraftState, ConfigError, ControlOutputs
from f22sim.contracts.rotations import normalise
from f22sim.physics import create_flight_model
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.atmosphere import standard_air

FOLDER = Path(__file__).parents[3] / "config" / "aircraft" / "f16"
DATA = load_aircraft(FOLDER)
POUND_KG = 0.45359237
SLUG_FT2 = 1.3558179483  # kg m2


def test_nasa_inertias_come_out_exactly_at_nasa_weight():
    fuel_kg = 20500 * POUND_KG - DATA.mass_without_fuel_kg
    inertia = DATA.fuel.inertia(DATA.inertia, fuel_kg)
    published = (9496, 55814, 63100, 982)  # NASA TP-1538 table I
    actual = (inertia.xx_kgm2, inertia.yy_kgm2, inertia.zz_kgm2, inertia.xz_kgm2)
    for ours, theirs in zip(actual, published, strict=True):
        assert ours == pytest.approx(theirs * SLUG_FT2, rel=1e-9)


def test_fuel_adds_inertia_and_every_load_is_a_possible_object():
    before = None
    for fuel_kg in (0.0, 1000.0, 2000.0, DATA.fuel.capacity_kg):
        now = DATA.fuel.inertia(DATA.inertia, fuel_kg)
        axes = now.xx_kgm2, now.yy_kgm2, now.zz_kgm2
        assert min(axes) > 0
        assert max(axes) <= sum(axes) - max(axes)  # true of any solid object
        if before:
            assert all(a > b for a, b in zip(axes, before, strict=True))
        before = axes
    assert DATA.fuel.inertia(DATA.inertia, -1.0) == DATA.fuel.inertia(DATA.inertia, 0.0)


def level(fuel_kg=2000.0):
    return AircraftState((0, 0, -3000), (200, 0, 0), (1, 0, 0, 0), fuel_kg=fuel_kg)


def test_more_fuel_than_the_tanks_hold_is_explained():
    model = create_flight_model(FOLDER)
    model.trim(level(3100))
    with pytest.raises(ConfigError, match="more than the tanks hold"):
        model.trim(level(3300))


@pytest.mark.parametrize("weight_lb", ["16000.0", "30000.0"])
def test_impossible_reference_weight_is_explained(tmp_path, weight_lb):
    folder = tmp_path / "copy"
    shutil.copytree(FOLDER, folder)
    file = folder / "aircraft.toml"
    text = file.read_text(encoding="utf-8")
    changed = text.replace(
        "inertia_weight_lb = { value = 20500.0", f"inertia_weight_lb = {{ value = {weight_lb}"
    )
    assert changed != text
    file.write_text(changed, encoding="utf-8")
    with pytest.raises(ConfigError, match="inertia_weight_lb"):
        load_aircraft(folder)


def changed_copy(tmp_path, name, old, new):
    folder = tmp_path / "copy"
    shutil.copytree(FOLDER, folder)
    file = folder / name
    text = file.read_text(encoding="utf-8")
    assert text.count(old) == 1
    file.write_text(text.replace(old, new), encoding="utf-8")
    return folder


# Too wide: the reference inertia minus half a tank leaves nothing. Too narrow or too wide in
# one direction only: no solid object is like that.
@pytest.mark.parametrize(
    ("axis", "old", "new"),
    [("pitch", "6.0", "30.0"), ("pitch", "6.0", "14.0"), ("roll", "3.2", "12.0")],
)
def test_impossible_inertia_is_explained(tmp_path, axis, old, new):
    key = f"fuel_{axis}_radius_ft = {{ value = "
    folder = changed_copy(tmp_path, "aircraft.toml", key + old, key + new)
    with pytest.raises(ConfigError, match=f"fuel_{axis}_radius_ft"):
        load_aircraft(folder)


def test_fuel_changes_how_fast_the_flying_aircraft_pitches():
    """The same push on the tail turns a heavier aircraft more slowly, exactly by its inertia."""
    model, controls = create_flight_model(FOLDER), ControlOutputs(tail_symmetric_rad=-0.3)

    def pitch_acceleration(fuel_kg):
        model.reset(replace(level(fuel_kg), controls=controls))
        return model.step(controls, 1e-5).state.rates_body_radps[1] / 1e-5

    light, heavy = (DATA.fuel.inertia(DATA.inertia, kg).yy_kgm2 for kg in (100.0, 3000.0))
    assert heavy > 1.05 * light
    ratio = pitch_acceleration(100.0) / pitch_acceleration(3000.0)
    assert ratio == pytest.approx(heavy / light, rel=1e-4)


def test_the_afterburner_of_the_flying_aircraft_builds_up_in_four_seconds():
    model = create_flight_model(FOLDER)
    trimmed = model.trim(level())
    model.reset(replace(trimmed, engine_power=(1.0, 1.0)))
    controls = replace(trimmed.controls, throttle=(1.0, 1.0), afterburner=True)
    powers = [model.step(controls, 1 / 120).state.engine_power[0] for _ in range(120 * 6)]
    assert powers[119] == pytest.approx(1.25, abs=0.01)
    assert powers[239] == pytest.approx(1.5, abs=0.01)
    assert powers[-1] > 1.99


def test_the_engine_stops_when_the_tank_is_empty():
    model = create_flight_model(FOLDER)
    trimmed = model.trim(level(0.5))
    model.reset(replace(trimmed, engine_power=(2.0, 2.0)))
    controls = replace(trimmed.controls, throttle=(1.0, 1.0), afterburner=True)
    for _ in range(360):
        after = model.step(controls, 1 / 120)
    assert after.state.fuel_kg == 0.0
    assert not after.state.controls.afterburner
    assert after.airspeed_mps < 205


# U.S. Standard Atmosphere 1976, table I, page 63: geopotential altitude m, temperature K,
# pressure mb, density kg/m3. https://ntrs.nasa.gov/citations/19770009539
@pytest.mark.parametrize(
    ("altitude_m", "temperature_k", "pressure_mb", "density"),
    [
        (26886, 223.536, 18.799, 2.9298e-2),
        (28868, 225.518, 13.904, 2.1478e-2),
        (30850, 227.500, 10.312, 1.5792e-2),
    ],
)
def test_air_above_20_km_matches_the_published_table(
    altitude_m, temperature_k, pressure_mb, density
):
    air = standard_air(altitude_m)
    assert air.temperature_k == pytest.approx(temperature_k, abs=0.01)
    assert air.pressure_pa == pytest.approx(pressure_mb * 100, rel=2e-4)
    assert air.density_kgpm3 == pytest.approx(density, rel=2e-4)


@pytest.mark.parametrize("border_m", [20000, 32000])
def test_the_layers_of_air_join_smoothly(border_m):
    below, above = standard_air(border_m - 1e-3), standard_air(border_m + 1e-3)
    assert below == pytest.approx(above, rel=1e-6)


def test_wild_flights_far_outside_the_tables_stay_finite():
    model = create_flight_model(FOLDER)
    chance = random.Random(16)
    for altitude_m in (0.0, 12000.0, 24000.0, 40000.0):
        model.reset(
            AircraftState(
                (0.0, 0.0, -altitude_m),
                tuple(chance.uniform(-900, 900) for _ in range(3)),
                normalise(tuple(chance.gauss(0, 1) for _ in range(4))),
                fuel_kg=20.0,
                engine_power=(2.0, 2.0),
            )
        )
        controls = ControlOutputs(throttle=(1.0, 1.0), afterburner=True)
        for _ in range(120 * 15):
            after = model.step(controls, 1 / 120)
            state = after.state
            numbers = (*state.velocity_body_mps, *state.rates_body_radps, state.fuel_kg)
            assert all(map(isfinite, (*numbers, after.mach, after.load_factor_g)))
