"""The detailed engine of config/aircraft/f16, against the published figures it is built on."""

import importlib.util
import shutil
from math import isfinite
from pathlib import Path

import pytest

from f22sim.contracts import ConfigError
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.atmosphere import standard_air
from f22sim.physics.engine import power_rate, thrust_and_fuel_flow
from f22sim.physics.propulsion_data import intake_recovery

FOLDER = Path(__file__).parents[3] / "config" / "aircraft" / "f16"
ENGINE = load_aircraft(FOLDER).engine
POUND_FORCE_N = 4.4482216
LB_PER_HOUR = 0.45359237 / 3600


def in_pounds(altitude_ft, mach, power):
    thrust_n, flow_kgps = thrust_and_fuel_flow(ENGINE, power, altitude_ft * 0.3048, mach)
    return thrust_n / POUND_FORCE_N, flow_kgps / LB_PER_HOUR


def test_the_thrust_files_are_what_the_described_method_gives():
    path = Path(__file__).with_name("derive_engine_tables.py")
    spec = importlib.util.spec_from_file_location("derive_engine_tables", path)
    derive = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(derive)
    for name, rows in derive.tables().items():
        file = derive.FOLDER / f"thrust_{name}_lbf.csv"
        assert file.read_text(encoding="utf-8") == derive.text(name, rows)


@pytest.mark.parametrize(
    ("altitude_ft", "mach", "power", "expected"),
    [
        # NASA TP-1538 table VI(b)
        (0, 0.2, 0.0, 635),
        (10000, 0.8, 1.0, 10176),
        (30000, 1.0, 1.0, 6100),
        (50000, 0.6, 2.0, 3215),
        # ICAS 2008-286 figure 4, read from the chart
        (0, 1.2, 2.0, 32100),
        (40000, 2.0, 2.0, 13900),
    ],
)
def test_published_thrust_is_kept(altitude_ft, mach, power, expected):
    assert in_pounds(altitude_ft, mach, power)[0] == pytest.approx(expected, rel=1e-6)


@pytest.mark.parametrize(
    ("altitude_ft", "mach", "power", "published_lb_per_hour", "tolerance"),
    [
        # ICAS 2008-286 table 1: standing at sea level
        (0, 0, 0.0, 1040, 1e-3),
        (0, 0, 1.0, 14690 * 0.72, 1e-3),
        (0, 0, 2.0, 23840 * 2.17, 1e-3),
        # Part power, placed between idle (670 lbf) and full dry thrust (14 690 lbf)
        (0, 0, (9300 - 670) / 14020, 9300 * 0.67, 0.01),
        (0, 0, (11170 - 670) / 14020, 11170 * 0.68, 0.01),
        (0, 0, (12410 - 670) / 14020, 12410 * 0.69, 0.01),
        # Table 2: measured in flight. Mach 0.95 follows from the measured temperature.
        (30000, 0.947, 1.0, 6196, 0.01),
        # Figure 5, read from the chart: 2.1 and 9.3 lb per second
        (20000, 0.82, 1.0, 2.1 * 3600, 0.05),
        (20000, 0.82, 2.0, 9.3 * 3600, 0.03),
    ],
)
def test_fuel_flow_matches_published_points(
    altitude_ft, mach, power, published_lb_per_hour, tolerance
):
    _, flow = in_pounds(altitude_ft, mach, power)
    assert flow == pytest.approx(published_lb_per_hour, rel=tolerance)


def test_everywhere_more_power_means_more_thrust_and_more_fuel():
    for altitude_m in range(-1000, 40001, 1000):
        for mach in (0.0, 0.3, 0.7, 0.95, 1.1, 1.5, 1.9, 2.3, 5.0):
            results = [
                thrust_and_fuel_flow(ENGINE, power, altitude_m, mach)
                for power in (0.0, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0)
            ]
            assert all(isfinite(number) for result in results for number in result)
            thrusts, flows = zip(*results, strict=True)
            # Outside the flight envelope NASA's table has more thrust at idle than at dry power.
            if altitude_m <= 12192 or mach > 0.4:
                assert list(thrusts) == sorted(thrusts)
            assert list(flows) == sorted(flows)
            assert flows[0] > 0


def test_shock_wave_losses_match_the_textbook():
    """NACA Report 1135, table II: total pressure ratio across a normal shock."""
    assert intake_recovery(0.9) == intake_recovery(1.0) == 1.0
    assert intake_recovery(1.0001) == pytest.approx(1.0, abs=1e-6)
    assert intake_recovery(1.5) == pytest.approx(0.9298, abs=1e-4)
    assert intake_recovery(2.0) == pytest.approx(0.7209, abs=1e-4)


def test_afterburner_lights_only_at_full_dry_power_and_then_builds_up():
    power, seconds, lit_at, full_at = 0.0, 0.0, None, None
    while seconds < 40:
        power += power_rate(power, 2.0, ENGINE.afterburner_rise_s) / 120
        seconds += 1 / 120
        lit_at = lit_at or (seconds if power > 1.0 else None)
        full_at = full_at or (seconds if power > 1.95 else None)
    assert 2 < lit_at < 10
    assert 3.5 < full_at - lit_at < 5
    # Switching it off is quick, and below full dry power nothing changes.
    assert power_rate(2.0, 1.0, 4.0) == power_rate(2.0, 1.0) < -1
    assert power_rate(0.5, 2.0, 4.0) == power_rate(0.5, 2.0)


@pytest.mark.parametrize("power", [0.5, 1.0, 2.0])
def test_above_the_tables_the_engine_weakens_with_the_air_pressure(power):
    top_m = ENGINE.altitude_m.points[-1]
    top = thrust_and_fuel_flow(ENGINE, power, top_m, 1.5)
    assert thrust_and_fuel_flow(ENGINE, power, top_m + 0.1, 1.5) == pytest.approx(top, rel=1e-4)
    share = standard_air(30000).pressure_pa / standard_air(top_m).pressure_pa
    assert share < 0.5
    higher = thrust_and_fuel_flow(ENGINE, power, 30000, 1.5)
    assert higher == pytest.approx([number * share for number in top])


@pytest.mark.parametrize("bad", ["-150", "0"])
def test_impossible_airflow_is_explained(tmp_path, bad):
    folder = tmp_path / "copy"
    shutil.copytree(FOLDER, folder)
    file = folder / "propulsion" / "airflow.csv"
    lines = file.read_text(encoding="utf-8").splitlines()
    lines[-1] = f"{lines[-1].split(',')[0]},{bad}"
    file.write_text("\n".join(lines) + "\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="airflow.csv"):
        load_aircraft(folder)
