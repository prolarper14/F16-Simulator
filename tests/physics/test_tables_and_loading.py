"""Interpolation, and clear messages for damaged aircraft files."""

import csv
import shutil
from math import inf, radians
from pathlib import Path

import pytest

from f22sim.contracts import ConfigError
from f22sim.physics import create_flight_model
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.tables import Axis, blend_rows, lookup

SHIPPED = Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation"


@pytest.fixture
def folder(tmp_path):
    return shutil.copytree(SHIPPED, tmp_path / "jet")


def edit(path, old, new):
    text = path.read_text(encoding="utf-8")
    assert old in text
    path.write_text(text.replace(old, new, 1), encoding="utf-8")


def test_axis_finds_the_cell_and_stops_at_the_edges():
    axis = Axis([0.0, 1.0, 3.0])
    assert axis.locate(2.0) == (1, 0.5)
    assert axis.locate(1.0) == (1, 0.0)
    assert axis.locate(-inf) == axis.locate(0.0) == (0, 0.0)
    assert axis.locate(inf) == axis.locate(3.0) == (1, 1.0)


def test_interpolation_is_exact_for_a_flat_slope():
    x, y = Axis([0.0, 1.0, 2.0]), Axis([0.0, 10.0])
    rows = [[2 * i + 0.3 * j for j in y.points] for i in x.points]
    assert lookup(rows, *x.locate(1.25), *y.locate(4.0)) == pytest.approx(2 * 1.25 + 0.3 * 4.0)
    assert blend_rows(rows, *x.locate(0.5)) == pytest.approx([1.0, 4.0])


def test_published_numbers_arrive_with_contract_signs():
    aero = load_aircraft(SHIPPED).aero
    with (SHIPPED / "cm.csv").open(encoding="utf-8") as file:
        lines = [row for row in csv.reader(file) if not row[0].startswith("#")]
    at_zero = next(row for row in lines if row[0] == "0")
    # Published elevator -24 (nose up) is our tail +24.
    assert aero.tail_rad.points[-1] == pytest.approx(radians(24))
    assert aero.cm[2][-1] == float(at_zero[1]) > 0


@pytest.mark.parametrize(
    ("file", "old", "new", "message"),
    [
        (
            "aircraft.toml",
            "wing_area_ft2 =",
            "wing_aera_ft2 =",
            "geometry.wing_area_ft2 is missing",
        ),
        ("aircraft.toml", "[tail]", "[tail]\ncolour_deg = 1", "tail.colour_deg is not a known"),
        ("aircraft.toml", "value = 300.0", "value = -300.0", "geometry.wing_area_ft2 must be betw"),
        ("aircraft.toml", "value = 300.0", 'value = "big"', "geometry.wing_area_ft2 must be a num"),
        ("aircraft.toml", "value = 300.0", "value = nan", "geometry.wing_area_ft2 must be a nor"),
        ("aircraft.toml", 'value = 300.0, tag = "published"', "value = 300.0", "needs a tag"),
        ("aircraft.toml", 'source = "WIKI"', 'source = "me"', "warnings.max_load_factor_g is publ"),
        ("aircraft.toml", 'source = "WIKI"', 'source = ["WIKI"]', "warnings.max_load_factor_g is"),
        ("aircraft.toml", "[sources]", "sources = 3\n[other]", "sources must be a section"),
        ("aircraft.toml", "value = 300.0", "value = 1" + "0" * 400, "geometry.wing_area_ft2 must"),
        ("aircraft.toml", "value = 300.0", "value = 1" + "0" * 5000, "not valid TOML"),
        ("aircraft.toml", "[mass]", "[mass", "not valid TOML"),
        ("aircraft.toml", "value = 2000.0", "value = 20000.0", "mass.reference_fuel_kg must be"),
        ("cz.csv", "# tag: published", "", "needs a line '# tag:'"),
        ("cz.csv", "0.77", "O.77", "line 5 has 'O.77'"),
        ("cz.csv", "0.77", "0.77,1", "line 5 has 3 entries, expected 2"),
        ("cz.csv", "\n5,", "\n6,", "the alpha column differs"),
        ("cx.csv", "\n5,", "\n0,", "cx.csv: each value in the first column must be"),
        ("cx.csv", ",12,24", ",24,12", "headings needs"),
        ("cn.csv", ",25,30", ",25,31", "its inputs differ from those in cl.csv"),
        ("damping.csv", "cxq", "cxx", "the columns must be cxq"),
        ("thrust_dry_lbf.csv", "0.2", "0.3", "its inputs differ"),
    ],
)
def test_mistakes_name_the_file_and_the_problem(folder, file, old, new, message):
    edit(folder / file, old, new)
    with pytest.raises(ConfigError) as problem:
        create_flight_model(folder)
    assert message in str(problem.value)
    assert file in str(problem.value)


@pytest.mark.parametrize("file", ["aircraft.toml", "cl_rudder.csv"])
def test_missing_files_are_named(folder, file):
    (folder / file).unlink()
    with pytest.raises(ConfigError, match=file):
        create_flight_model(folder)
