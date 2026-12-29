import pytest

from f22sim.physics.atmosphere import standard_air

# U.S. Standard Atmosphere 1976, NASA-TM-X-74335, table I (geopotential altitude), pages 52-60:
# altitude m, temperature K, pressure mb, density kg/m3.
# https://ntrs.nasa.gov/api/citations/19770009539/downloads/19770009539.pdf
PUBLISHED = [
    (0, 288.150, 1013.25, 1.2250),
    (1000, 281.650, 898.74, 1.1116),
    (3000, 268.650, 701.08, 0.90912),
    (5000, 255.650, 540.19, 0.73612),
    (11000, 216.650, 226.32, 0.36392),
    (15000, 216.650, 120.44, 0.19367),
    (20000, 216.650, 54.748, 0.088035),
]


@pytest.mark.parametrize(("altitude_m", "temperature_k", "pressure_mb", "density"), PUBLISHED)
def test_matches_the_published_table(altitude_m, temperature_k, pressure_mb, density):
    air = standard_air(altitude_m)
    assert air.temperature_k == pytest.approx(temperature_k, rel=1e-3)
    assert air.pressure_pa == pytest.approx(pressure_mb * 100, rel=1e-3)
    assert air.density_kgpm3 == pytest.approx(density, rel=1e-3)


def test_is_smooth_and_safe_outside_the_standard_range():
    assert standard_air(-500) == standard_air(0)
    below, above = standard_air(10999.999), standard_air(11000.001)
    assert below.pressure_pa == pytest.approx(above.pressure_pa, rel=1e-6)
    assert 0 < standard_air(80000).density_kgpm3 < standard_air(20000).density_kgpm3
    assert standard_air(1e7).density_kgpm3 >= 0
