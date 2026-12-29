"""Protects the numbers in config/aircraft/f16_validation against typing mistakes.

The published flight cases use only a small part of the tables, so a wrong entry elsewhere
would go unnoticed there. Thrust and damping are compared with a second copy read from NASA's
report. The rest have no second copy, so a fingerprint shows whether they have changed.
"""

import hashlib
import tomllib
from math import radians
from pathlib import Path

import pytest

from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.tables import load_csv

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16_validation"
NASA = tomllib.loads((Path(__file__).parent / "nasa_tp1538.toml").read_text(encoding="utf-8"))
NASA_POUND_FORCE_N = 4.448  # the rounded factor that reproduces all of NASA's newtons

FINGERPRINTS = {
    "cl.csv": "b0e529cd8ea0b85c",
    "cl_aileron.csv": "65a61d93b4eb0b88",
    "cl_rudder.csv": "91743c1982e9e286",
    "cm.csv": "6b931243f3e41fa4",
    "cn.csv": "9b1be8ee424b9b44",
    "cn_aileron.csv": "6fe803131f454234",
    "cn_rudder.csv": "8d8b785074bcffee",
    "cx.csv": "a288444ad522d8f1",
    "cz.csv": "e8acf406f0e30768",
    "damping.csv": "3fc5db8810312472",
    "thrust_afterburner_lbf.csv": "099921892b88d75c",
    "thrust_dry_lbf.csv": "1f4c016a0f53c025",
    "thrust_idle_lbf.csv": "ebd597023da70d50",
}


def fingerprint(path):
    """Depends on the numbers only, not on notes, spaces or line endings."""
    table = load_csv(path)
    numbers = repr((table.column_names, table.row_points, table.rows))
    return hashlib.sha256(numbers.encode()).hexdigest()[:16]


def test_every_table_has_a_fingerprint():
    assert {path.name for path in FOLDER.glob("*.csv")} == set(FINGERPRINTS)


@pytest.mark.parametrize("name", FINGERPRINTS)
def test_table_has_not_changed(name):
    current = fingerprint(FOLDER / name)
    assert current == FINGERPRINTS[name], (
        f"\nThe numbers in {FOLDER / name} have changed.\n"
        "If you did not mean to change them, undo it: git restore <that file>.\n"
        "If you did: check every changed number against its source, update VALIDATION.md, "
        f'then set FINGERPRINTS["{name}"] = "{current}" in tests/physics/test_table_data.py.'
    )


@pytest.mark.parametrize("name", ["idle", "dry", "afterburner"])
def test_thrust_matches_nasa_table_vi(name):
    """Our pounds against NASA's newtons, to the last printed digit."""
    nasa = NASA["thrust_n"]
    ours = load_csv(FOLDER / f"thrust_{name}_lbf.csv")
    assert ours.row_points == pytest.approx([h / 0.3048 for h in nasa["altitude_m"]])
    assert ours.column_points() == (0.0, *nasa["mach"])
    for our_row, nasa_row in zip(ours.rows, nasa[name], strict=True):
        newtons = [pounds * NASA_POUND_FORCE_N for pounds in our_row[1:]]  # NASA lacks Mach 0
        assert newtons == pytest.approx(nasa_row, abs=0.6)


def test_damping_matches_nasa_table_iii():
    """The textbook merged NASA's flaps-up values and the changes caused by the flaps.

    The flaps retract with alpha at 1.38 degrees per degree (NASA appendix A). Their position
    at alpha 0 also depends on speed; 0.42 degrees is our fit, which reproduces the textbook.
    It affects only alpha 0 to 15; below and above, the flaps are fully up or down.
    """
    ours = load_csv(FOLDER / "damping.csv")
    for column, name in enumerate(ours.column_names):
        # Half a unit in the last digit of both sources, plus the uncertainty of the fit.
        tolerance = {"cxq": 0.011, "cmq": 0.011, "czq": 0.06}.get(name, 0.0011)
        for row, alpha_deg in enumerate(ours.row_points):
            flap_deg = min(25.0, max(0.0, 1.38 * alpha_deg + 0.42))
            expected = NASA["damping"][name][row]
            if flap_deg < 25.0:
                expected += NASA["damping_flap_change"][name][row] * (1.0 - flap_deg / 25.0)
            assert ours.rows[row][column] == pytest.approx(expected, abs=tolerance), (
                f"{name} at alpha {alpha_deg}"
            )


def test_surface_limits_match_nasa_appendix_a():
    data = load_aircraft(FOLDER)
    for actuator, limit_deg, rate_degps in (
        (data.tail, 25.0, 60.0),
        (data.aileron, 21.5, 80.0),
        (data.rudder, 30.0, 120.0),
    ):
        assert actuator.limit_rad == pytest.approx(radians(limit_deg))
        assert actuator.rate_limit_radps == pytest.approx(radians(rate_degps))
        assert actuator.lag_s == 0.0495
