import tomllib
from pathlib import Path

import pytest

from f22sim.contracts import ConfigError
from f22sim.flightcontrol import create_flight_controller

FOLDER = Path(__file__).parents[2] / "config" / "flightcontrol"
FILES = sorted(FOLDER.glob("*.toml"))
LINE = 'loop_deg_per_g = { value = 1.5, tag = "published", source = "TP1538, figure 62(a)" }'


def test_both_aircraft_have_a_file():
    assert {path.stem for path in FILES} == {"f16", "f16_validation"}


@pytest.mark.parametrize("path", FILES, ids=lambda path: path.stem)
def test_supplied_files_load(path):
    create_flight_controller(path)


def test_the_validation_file_differs_only_in_the_missing_controls():
    full, reduced = (
        tomllib.loads((FOLDER / f"{name}.toml").read_text("utf-8"))
        for name in ("f16", "f16_validation")
    )
    different = {
        (section, key)
        for section, table in full.items()
        for key in table
        if table[key] != reduced[section][key]
    }
    assert different == {
        ("roll", "differential_tail_per_aileron"),
        ("leading_edge_flap", "max_deg"),
        ("speed_brake", "open_deg"),
    }


@pytest.mark.parametrize(
    "old, new, complaint",
    [
        (LINE, "", "pitch.loop_deg_per_g is missing"),
        (LINE, "loop_deg_per_g = 1.5", "pitch.loop_deg_per_g must look like"),
        (LINE, 'loop_deg_per_g = { value = "x", tag = "tuned" }', "must be a number"),
        (LINE, 'loop_deg_per_g = { value = true, tag = "tuned" }', "must be a number"),
        (LINE, 'loop_deg_per_g = { value = nan, tag = "tuned" }', "must be between"),
        (LINE, 'loop_deg_per_g = { value = 1e9, tag = "tuned" }', "must be between"),
        (LINE, "loop_deg_per_g = { value = 1.5 }", "needs a tag"),
        (LINE, 'loop_deg_per_g = { value = 1.5, tag = "published" }', "needs a source"),
        (LINE, LINE.replace("TP1538", "MADE_UP"), "needs a source"),
        (LINE, LINE.replace("source", "sauce"), "unknown part"),
        (LINE, LINE + "\nextra = 1", "pitch.extra is not a known setting"),
        ("[yaw]", "[jaw]", "jaw is not a known setting"),
        ("[[20.0, 1.0], [40.0, 0.0]]", "[[40.0, 1.0], [20.0, 0.0]]", "must increase"),
        ("[[20.0, 1.0], [40.0, 0.0]]", "[[20.0, 1.0], [40.0]]", "must be a pair"),
        ("[[20.0, 1.0], [40.0, 0.0]]", "[[20.0, 1.0], [40.0, 7.0]]", "must be between"),
        ("[[20.0, 1.0], [40.0, 0.0]]", "[]", "list of points"),
        ("alpha_limit_soft_deg = { value = 15.0", "alpha_limit_soft_deg = { value = 25.0", "soft"),
        ("min_deg = { value = 0.0", "min_deg = { value = 30.0", "min_deg"),
        ("[pitch]", "[pitch", "not valid TOML"),
    ],
)
def test_bad_files_name_the_file_and_the_setting(tmp_path, old, new, complaint):
    text = (FOLDER / "f16.toml").read_text("utf-8")
    assert text.count(old) == 1
    path = tmp_path / "broken.toml"
    path.write_text(text.replace(old, new), "utf-8")
    with pytest.raises(ConfigError, match="broken.toml") as problem:
        create_flight_controller(path)
    assert complaint in str(problem.value)


def test_missing_file(tmp_path):
    with pytest.raises(ConfigError, match="nothing.toml"):
        create_flight_controller(tmp_path / "nothing.toml")


def test_missing_section(tmp_path):
    text = (FOLDER / "f16.toml").read_text("utf-8")
    path = tmp_path / "short.toml"
    path.write_text(text[: text.index("[leading_edge_flap]")], "utf-8")
    with pytest.raises(ConfigError, match=r"\[leading_edge_flap\] is missing"):
        create_flight_controller(path)
