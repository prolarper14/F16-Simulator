import pytest

from f22sim.contracts import units


def test_known_values():
    assert units.feet_to_metres(1000) == pytest.approx(304.8)
    assert units.knots_to_mps(3600) == pytest.approx(1852)


def test_round_trips():
    assert units.metres_to_feet(units.feet_to_metres(123)) == pytest.approx(123)
    assert units.mps_to_knots(units.knots_to_mps(123)) == pytest.approx(123)
