"""The F-16A's own tables: compared with NASA's report, and protected against slips.

Every entry was also checked against the scanned pages when the tables were made; see
config/aircraft/f16/AERODYNAMICS.md. The fingerprints show whether they changed since.
"""

import hashlib
import json
import shutil
import tomllib
from math import radians
from pathlib import Path

import pytest

from f22sim.contracts import ConfigError
from f22sim.physics import create_flight_model
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.tables import load_csv

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16"
AERO = FOLDER / "aero"
HERE = Path(__file__).parent
NASA = tomllib.loads((HERE / "nasa_tp1538_tables.toml").read_text(encoding="utf-8"))
FINGERPRINTS = json.loads((HERE / "f16_table_fingerprints.json").read_text(encoding="utf-8"))


def fingerprint(path):
    """Depends on the numbers only, not on notes, spaces or line endings."""
    table = load_csv(path)
    numbers = repr((table.column_names, table.row_points, table.rows))
    return hashlib.sha256(numbers.encode()).hexdigest()[:16]


def test_every_table_has_a_fingerprint():
    assert {path.name for path in AERO.glob("*.csv")} == set(FINGERPRINTS)


@pytest.mark.parametrize("name", FINGERPRINTS)
def test_table_has_not_changed(name):
    current = fingerprint(AERO / name)
    assert current == FINGERPRINTS[name], (
        f"\nThe numbers in {AERO / name} have changed.\n"
        "If you did not mean to change them, undo it: git restore <that file>.\n"
        "If you did: check them against the source named in the file, then put "
        f'"{current}" in tests/physics/f16_table_fingerprints.json.'
    )


@pytest.mark.parametrize("name", ["damping", "damping_flap_up", "small_corrections"])
def test_tables_match_a_second_reading_of_nasa_table_iii(name):
    table = load_csv(AERO / f"{name}.csv")
    for column, key in enumerate(table.column_names):
        assert [row[column] for row in table.rows] == NASA[name][key], key


@pytest.mark.parametrize("path", sorted(AERO.glob("c[yln]*.csv")), ids=lambda path: path.stem)
def test_no_sideways_push_without_sideslip_or_deflection(path):
    """NASA removed the small left-right difference that the model showed at sideslip 0."""
    table = load_csv(path)
    middle = table.column_points().index(0.0)
    if "aileron" not in path.stem and "rudder" not in path.stem:
        assert all(row[middle] == 0.0 for row in table.rows)


def test_surface_limits_match_nasa_appendix_a():
    data = load_aircraft(FOLDER)
    for actuator, low_deg, high_deg, rate_degps, lag_s in (
        (data.tail, -25, 25, 60, 0.0495),
        (data.aileron, -21.5, 21.5, 80, 0.0495),
        (data.rudder, -30, 30, 120, 0.0495),
        (data.leading_edge_flap, 0, 25, 25, 0.136),
        (data.speed_brake, 0, 60, 30, 0.1),  # NASA gives only the 60 degrees
    ):
        assert actuator.clamp(9.0) == pytest.approx(radians(high_deg))
        assert actuator.clamp(-9.0) == pytest.approx(radians(low_deg))
        assert actuator.rate_limit_radps == pytest.approx(radians(rate_degps))
        assert actuator.lag_s == lag_s


@pytest.mark.parametrize(
    ("file", "old", "new", "message"),
    [
        ("aero/cx_tail_m10.csv", "\n5,", "\n6,", "the alpha column differs"),
        ("aero/cn_rudder.csv", ",25,30", ",25,31", "the sideslip angles differ"),
        ("aero/cl_flap_up.csv", "\n45,", "\n46,", "the alpha column differs"),
        ("aero/damping_flap_up.csv", "cxq", "cxx", "the columns must be cxq"),
        ("aero/mach_cz.csv", "\n0.2,0", "\n0.2,1", "the first Mach number must change nothing"),
        ("aero/mach_rudder.csv", "1200", "1300", "its inputs differ from those in mach_aileron"),
        ("aero/mach_factors.csv", ",tail,", ",tale,", "the columns must be lift_centre_shift"),
        ("aero/tail_moment_factor.csv", "\n25,", "\n26,", "needs one value for tail"),
        ("aircraft.toml", "drag_fraction", "dragg_fraction", "mach_effects.drag_fraction is miss"),
        ("aircraft.toml", "lift_fraction = { value = 1.0", "lift_fraction = { value = 2.0", "betw"),
    ],
)
def test_mistakes_name_the_file_and_the_problem(tmp_path, file, old, new, message):
    folder = shutil.copytree(FOLDER, tmp_path / "jet")
    path = folder / file
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")
    with pytest.raises(ConfigError) as problem:
        create_flight_model(folder)
    assert message in str(problem.value)
    assert Path(file).name in str(problem.value)


def test_a_missing_table_is_named(tmp_path):
    folder = shutil.copytree(FOLDER, tmp_path / "jet")
    (folder / "aero" / "cy_rudder.csv").unlink()
    with pytest.raises(ConfigError, match=r"cy_rudder\.csv"):
        create_flight_model(folder)
