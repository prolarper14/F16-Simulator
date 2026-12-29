"""The F-16A's force and moment build-up, written a second time from NASA's printed equations.

Source: NASA TP-1538, printed pages 37 to 40. This file has its own reader and its own
interpolation, and keeps NASA's names, units (degrees) and signs. It uses nothing from the
program except the function under test, so a wrong sign, length or term there shows up here.

With both switches in aircraft.toml at 0 the program must equal those equations. With them at
1 it adds the sideways push of figure 45 and uses our own speed brake.
"""

import csv
import random
import shutil
from dataclasses import replace
from math import cos, radians, sin
from pathlib import Path

import numpy as np
import pytest

from f22sim.physics.aerodynamics import Surfaces
from f22sim.physics.aircraft_data import load_aircraft
from f22sim.physics.tunnel_aerodynamics import forces_and_moments

FOLDER = Path(__file__).parents[2] / "config" / "aircraft" / "f16"
OURS = load_aircraft(FOLDER).aero
FOOT = 0.3048
SPAN, CHORD, WING_AREA = 30 * FOOT, 11.32 * FOOT, 300 * FOOT**2
CG_REFERENCE = 0.35  # NASA's tables are about this fraction of the mean chord


def read(name):
    lines = (FOLDER / "aero" / f"{name}.csv").read_text(encoding="utf-8").splitlines()
    head, *rows = csv.reader(line for line in lines if not line.startswith("#"))
    numbers = np.array(rows, dtype=float)
    return head[1:], numbers[:, 0], numbers[:, 1:]


TABLES = {file.stem: read(file.stem) for file in (FOLDER / "aero").glob("*.csv")}


def column(name, heading, alpha):
    heads, alphas, numbers = TABLES[name]
    return np.interp(alpha, alphas, numbers[:, heads.index(heading)])


def table(name, alpha, across):
    """Straight-line interpolation both ways. np.interp holds the last value outside."""
    heads, alphas, numbers = TABLES[name]
    along = [np.interp(alpha, alphas, numbers[:, j]) for j in range(len(heads))]
    return np.interp(across, [float(head) for head in heads], along)


def with_tail(name, tails, alpha, beta, tail):
    files = {-25: "m25", -10: "m10", 0: "0", 10: "p10", 25: "p25"}
    return np.interp(tail, tails, [table(f"{name}_tail_{files[t]}", alpha, beta) for t in tails])


@pytest.fixture(scope="module")
def nasa_aero(tmp_path_factory):
    """NASA's own model: no sideways push, and its table for the speed brake with flaps."""
    folder = shutil.copytree(FOLDER, tmp_path_factory.mktemp("nasa") / "jet")
    file = folder / "aircraft.toml"
    text = file.read_text(encoding="utf-8")
    for name in ("asymmetry_fraction", "speed_brake_fraction"):
        assert f"{name} = {{ value = 1.0" in text
        text = text.replace(f"{name} = {{ value = 1.0", f"{name} = {{ value = 0.0")
    file.write_text(text, encoding="utf-8")
    return load_aircraft(folder).aero


def nasa_coefficients(alpha, beta, tail, aileron, rudder, flap, brake, rates, speed, cg):
    """Cx,t Cy,t Cz,t Cl,t Cm,t Cn,t. Degrees with NASA's signs; rates in rad/s; m/s."""
    p, q, r = rates
    lef = 1 - flap / 25
    sb = brake / 60
    alpha_lef = min(alpha, 45)  # the flap-up tables stop at 45 degrees
    five, three = (-25, -10, 0, 10, 25), (-25, 0, 25)

    def damping(name):
        return column("damping", name, alpha) + column("damping_flap_up", name, alpha) * lef

    def flap_change(name, tail_0):
        return table(f"{name}_flap_up", alpha_lef, beta) - table(tail_0, alpha_lef, beta)

    def longitudinal(name):
        return (
            flap_change(name, f"{name}_tail_0") * lef
            + column("recovery_setting", name, alpha) * sb
            + CHORD * q / (2 * speed) * damping(f"{name}q")
        )

    cx = with_tail("cx", five, alpha, beta, tail) + longitudinal("cx")
    cz = with_tail("cz", five, alpha, beta, tail) + longitudinal("cz")
    _, tail_angles, factor = TABLES["tail_moment_factor"]
    cm = (
        with_tail("cm", five, alpha, beta, tail) * np.interp(tail, tail_angles, factor[:, 0])
        + cz * (CG_REFERENCE - cg)
        + longitudinal("cm")
        + column("small_corrections", "cm", alpha)
        + table("cm_deep_stall", alpha, tail)
    )

    def sideways(name, tail_0):
        """Everything but the first term, for Cy, Cl and Cn alike."""
        aileron_change = table(f"{name}_aileron", alpha, beta) - table(tail_0, alpha, beta)
        aileron_lef_change = (
            table(f"{name}_aileron_flap_up", alpha_lef, beta)
            - table(f"{name}_flap_up", alpha_lef, beta)
            - (table(f"{name}_aileron", alpha_lef, beta) - table(tail_0, alpha_lef, beta))
        )
        rudder_change = table(f"{name}_rudder", alpha, beta) - table(tail_0, alpha, beta)
        return (
            flap_change(name, tail_0) * lef
            + (aileron_change + aileron_lef_change * lef) * aileron / 20
            + rudder_change * rudder / 30
            + SPAN / (2 * speed) * (damping(f"{name}r") * r + damping(f"{name}p") * p)
        )

    cy = table("cy", alpha, beta) + sideways("cy", "cy")
    cn = (
        with_tail("cn", three, alpha, beta, tail)
        + sideways("cn", "cn_tail_0")
        - cy * (CG_REFERENCE - cg) * CHORD / SPAN
        + column("small_corrections", "cn_per_beta_deg", alpha) * beta
    )
    cl = (
        with_tail("cl", three, alpha, beta, tail)
        + sideways("cl", "cl_tail_0")
        + column("small_corrections", "cl_per_beta_deg", alpha) * beta
    )
    return np.array([cx, cy, cz, cl, cm, cn])


def our_changes(alpha, tail, brake, cg):
    """What our own speed brake and the sideways push change in nasa_coefficients."""
    sb = brake / 60
    plates = 14.1 * sin(radians(60)) / 300 * 1.17 * 0.63  # at low speed
    old = [column("recovery_setting", name, alpha) for name in ("cx", "cz", "cm")]
    cx = (-plates * cos(radians(alpha)) - old[0]) * sb
    cz = (-plates * sin(radians(alpha)) - old[1]) * sb
    brake_cm = column("speed_brake_moment", "cm", alpha) * max(tail, 0) / 25
    cm = (brake_cm - old[2]) * sb + cz * (CG_REFERENCE - cg)
    cy, cl, cn = (column("asymmetry", name, alpha) for name in ("cy", "cl", "cn"))
    return np.array([cx, cy, cz, cl, cm, cn - cy * (CG_REFERENCE - cg) * CHORD / SPAN])


def model_coefficients(
    aero, alpha, beta, tail, aileron, rudder, flap, brake, rates, speed, cg, mach=0.1, density=1.0
):
    """The same from the program, whose tail, aileron and rudder have the opposite signs."""
    surfaces = Surfaces(
        tail=-radians(tail),
        aileron=-radians(aileron),
        rudder=-radians(rudder),
        leading_edge_flap=radians(flap),
        speed_brake=radians(brake),
    )
    (x, y, z), (roll, pitch, yaw) = forces_and_moments(
        replace(aero, cg_ahead_m=(CG_REFERENCE - cg) * CHORD),
        density,
        speed,
        mach,
        radians(alpha),
        radians(beta),
        rates,
        surfaces,
    )
    push = 0.5 * density * speed**2 * WING_AREA
    moments = np.array([roll / SPAN, pitch / CHORD, yaw / SPAN])
    return np.array([x, y, z, *moments]) / push


def test_build_up_equals_nasas_equations(nasa_aero):
    chance = random.Random(1538)
    for _ in range(500):
        case = dict(
            alpha=chance.uniform(-20, 90),
            beta=chance.uniform(-30, 30),
            tail=chance.uniform(-25, 25),
            aileron=chance.uniform(-21.5, 21.5),
            rudder=chance.uniform(-30, 30),
            flap=chance.uniform(0, 25),
            brake=chance.uniform(0, 60),
            rates=[chance.uniform(-3, 3) for _ in range(3)],
            speed=chance.uniform(30, 300),
            cg=chance.choice((0.30, 0.35, 0.39)),
        )
        expected = nasa_coefficients(**case)
        assert model_coefficients(nasa_aero, **case) == pytest.approx(expected, abs=1e-11), case
        expected += our_changes(*(case[name] for name in ("alpha", "tail", "brake", "cg")))
        assert model_coefficients(OURS, **case) == pytest.approx(expected, abs=1e-11), case


@pytest.mark.parametrize(
    ("control", "axis", "mach", "pressure_psf", "factor"),
    # Entries of mach_rudder.csv and mach_aileron.csv, then the middle of a table cell.
    [
        ("rudder", 5, 0.9, 500, 1.03),
        ("rudder", 5, 1.6, 1200, 0.22),
        ("rudder", 5, 0.95, 1000, (5 / 6) * (0.93 + 0.80) / 2 + (1 / 6) * (0.62 + 0.52) / 2),
        ("aileron", 3, 0.9, 500, 0.71),
        ("aileron", 3, 1.6, 1200, 0.17),
    ],
)
def test_mach_and_pressure_weaken_rudder_and_aileron(control, axis, mach, pressure_psf, factor):
    speed = 250.0
    density = 2 * pressure_psf * 47.880259 / speed**2

    def effect(mach):
        still = dict(alpha=3, beta=2, tail=0, aileron=0, rudder=0, flap=5, brake=0)
        still |= dict(rates=(0, 0, 0), speed=speed, cg=0.35, mach=mach, density=density)
        turned = still | {control: -10}
        return model_coefficients(OURS, **turned) - model_coefficients(OURS, **still)

    slow, fast = effect(0.1), effect(mach)
    assert slow[axis] > 0.005
    assert fast[axis] / slow[axis] == pytest.approx(factor, rel=1e-6)
